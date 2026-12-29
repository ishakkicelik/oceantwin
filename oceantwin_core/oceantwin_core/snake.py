"""Articulated underwater robot: a chain of links with motors in the joints and thrusters along the body.

The model is that of the Eelume robot in eelume.m (Marine Systems Simulator, H. M. Schmidt-Didlaukies, December 2026, MIT License). Every
link is a cylinder with its own mass, added mass, drag, weight and buoyancy. MSS solves the motion with the articulated-body algorithm.
Here it is written with the matrix J of every link instead, which gives the same motion:

    nu_i = J_i(theta) [nu, theta_dot]                     velocity of link i in its own axes
    sum J_i' M_i J_i  [nu_dot, theta_ddot] = [0, T] + sum J_i' (f_i - M_i a_i)

M_i is the mass of the link with its added mass, f_i all other loads on it, a_i the part of its acceleration that does not depend on
nu_dot and theta_ddot, and T the torques of the motors. The water has the same velocity at all links, that at the origin.

The origin is the middle of the base link, the fifth of nine. The commands are the torques of the joints in N m and the thrusts in N.
inner holds the angles of the joints and then their rates. A joint stops at its largest angle.
"""
from math import pi, radians

import numpy as np

from .actuators import Lag
from .frames import cross, skew
from .vehicles import Vehicle

POINTS = 10  # of every link where the drag across it is evaluated, as in eelumeDrag.m


def _crosses(a, b):
    return np.stack([a[:, 1] * b[:, 2] - a[:, 2] * b[:, 1], a[:, 2] * b[:, 0] - a[:, 0] * b[:, 2], a[:, 0] * b[:, 1] - a[:, 1] * b[:, 0]], 1)


class Snake(Vehicle):
    kind = 'snake'

    def __init__(self, cfg):
        k, joints, thrusters = cfg['links'], cfg['joints'], cfg['thrusters']
        self.length = np.asarray(k['length'], float)
        self.count, self.joints, self.thrusters = n, m, f = len(self.length), len(joints['axes']), len(thrusters['link'])
        if m != n - 1 or n % 2 == 0:
            raise ValueError(f"{cfg['name']}: a chain with {n} links needs {n - 1} joints and a link in the middle")
        self.command_names = tuple(f'joint_{i + 1}_nm' for i in range(m)) + tuple(f'thruster_{i + 1}_n' for i in range(f))
        super().__init__(cfg)
        self.base = n // 2
        r, L = float(k['radius']), self.length
        self.radius = r
        low = np.asarray(k['center_of_gravity'], float)  # m below the axis
        water = self.rho * pi * r * r
        displaced = water * L
        mass = k['mass_ratio'] * displaced
        self.M, self.added = np.zeros((n, 6, 6)), np.zeros((n, 6, 6))
        self.displaced, self.half = displaced, 0.5 * L
        for i in range(n):
            # Body: a full cylinder and a thin rod below its axis that gives the low center of gravity
            rod = abs(low[i]) / r * mass[i]
            full, long = mass[i] - rod, L[i] ** 2 / 3.0
            inertia = full * np.diag([0.5 * r * r, 0.25 * r * r + long, 0.25 * r * r + long])
            inertia += rod * np.array([[low[i] ** 2, 0.0, -0.5 * L[i] * low[i]], [0.0, low[i] ** 2 + long, 0.0], [-0.5 * L[i] * low[i], 0.0, long]])
            S = mass[i] * skew([0.5 * L[i], 0.0, low[i]])
            self.M[i, :3, :3], self.M[i, :3, 3:], self.M[i, 3:, :3], self.M[i, 3:, 3:] = mass[i] * np.eye(3), -S, S, inertia
            # Water: the added mass of a slender cylinder
            a, across, roll = k['added_mass_along'][i] * displaced[i], k['added_mass_across'][i] * displaced[i], k['added_mass_roll'][i] * displaced[i]
            A = self.added[i]
            A[range(6), range(6)] = a, across, across, roll * r * r, across * long, across * long
            A[2, 4] = A[4, 2] = -0.5 * across * L[i]
            A[1, 5] = A[5, 1] = 0.5 * across * L[i]
        self.mass_of, self.total = mass, self.M + self.added
        self.low = np.column_stack([0.5 * L, np.zeros(n), low])
        self.along = 0.5 * water * np.asarray(k['drag_along'], float)
        self.rolling = 0.5 * water * r * r * L * np.asarray(k['drag_roll'], float)
        self.across = self.rho * r * np.asarray(k['drag_across'], float)
        self.x = np.linspace(0.0, 1.0, POINTS) * L[:, None]
        part = np.ones(POINTS)
        part[[0, -1]] = 0.5
        self.part = part * (L[:, None] / (POINTS - 1))
        self.axis = np.array([{'x': 0, 'y': 1, 'z': 2}[a] for a in joints['axes']])
        self.max_torque, self.max_joint = float(joints['max_torque']), radians(joints['max_angle_deg'])
        self.max_thrust = float(thrusters['max_thrust'])
        self.link_of = np.asarray(thrusters['link'], int) - 1
        d = np.asarray(thrusters['direction'], float)
        d = d / np.linalg.norm(d, axis=1)[:, None]
        self.b = np.concatenate([d, _crosses(np.asarray(thrusters['position'], float), d)], 1)
        self.limit = np.array([self.max_torque] * m + [self.max_thrust] * f)
        self.lag = Lag([*[0.0] * m, *[thrusters.get('time_constant', 0.0)] * f], m + f)
        self.actuator, self.inner = np.zeros(m + f), np.zeros(2 * m)
        self.weight, self.buoyancy = float(mass.sum() * self.g), float(displaced.sum() * self.g)
        self.mass = float(mass.sum())
        links, joint = np.arange(n)[:, None], np.arange(m)
        self.beyond = np.where(joint >= self.base, links > joint, 0.0) - np.where(joint < self.base, links <= joint, 0.0)
        # The straight robot as one body, for the places in the program that need one mass matrix and two centers
        self.middle = np.array([0.5 * L[self.base], 0.0, 0.0])
        J, _, place, _ = self._links(np.zeros(m), np.zeros(m), np.zeros(6))
        self.MRB, self.MA = (np.einsum('iab,iac,icd->bd', J[:, :, :6], X, J[:, :, :6]) for X in (self.M, self.added))
        centers = np.array([p + q for p, q in zip(place, self.low)]) - self.middle
        self.r_g = mass @ centers / mass.sum()
        self.r_b = displaced @ (centers * [1.0, 1.0, 0.0]) / displaced.sum()
        self._finish()

    def _links(self, theta, rate, nu):
        """J of every link, turning matrices to the base axes, places of the beginning of the links in base axes, and a."""
        n, base, k = self.count, self.base, self.axis
        # The chain of turns, in both directions from the base
        c, s, m = np.cos(theta), np.sin(theta), np.arange(self.joints)
        R = np.zeros((self.joints, 3, 3))  # joint j turns link j + 1 against link j
        e, f = (k + 1) % 3, (k + 2) % 3
        R[m, k, k], R[m, e, e], R[m, f, f], R[m, e, f], R[m, f, e] = 1.0, c, c, -s, s
        turn, place = np.empty((n, 3, 3)), np.empty((n, 3))
        turn[base], place[base] = np.eye(3), 0.0
        for i in range(base + 1, n):
            turn[i] = turn[i - 1] @ R[i - 1]
            place[i] = place[i - 1] + self.length[i - 1] * turn[i - 1][:, 0]
        for i in range(base - 1, -1, -1):
            turn[i] = turn[i + 1] @ R[i].T
            place[i] = place[i + 1] - self.length[i] * turn[i][:, 0]
        # Every joint turns all links beyond it, seen from the base. All vectors here are in base axes
        axis = turn[m + 1, :, k]
        way = place[:, None] - place[None, 1:]  # from the joints to the links
        w = self.beyond[:, :, None] * axis  # (link, joint, 3)
        v = np.stack([w[..., 1] * way[..., 2] - w[..., 2] * way[..., 1], w[..., 2] * way[..., 0] - w[..., 0] * way[..., 2],
                      w[..., 0] * way[..., 1] - w[..., 1] * way[..., 0]], -1)
        J = np.zeros((n, 6, 6 + self.joints))
        back = turn.transpose(0, 2, 1)
        J[:, :3, :3] = J[:, 3:, 3:6] = back
        far = place - self.middle
        S = np.zeros((n, 3, 3))
        S[:, 0, 1], S[:, 0, 2], S[:, 1, 2] = far[:, 2], -far[:, 1], far[:, 0]
        J[:, :3, 3:6] = back @ (S - S.transpose(0, 2, 1))
        J[:, :3, 6:], J[:, 3:, 6:] = back @ v.transpose(0, 2, 1), back @ w.transpose(0, 2, 1)
        # Part of the acceleration that comes from the velocities: the sum over the joints of (velocity of the link) x (velocity by the joint)
        self._v = J[:, :, :6] @ nu + J[:, :, 6:] @ rate
        return J, turn, place, self._bias(rate, R) if rate.any() else np.zeros((n, 6))

    def _bias(self, rate, R):
        v, base, out = self._v, self.base, np.zeros((self.count, 6))
        for i in (*range(base + 1, self.count), *range(base - 1, -1, -1)):
            ahead = i > base
            j, p = (i - 1, i - 1) if ahead else (i, i + 1)
            back = R[j].T if ahead else R[j]
            offset = np.array([self.length[j], 0.0, 0.0]) if ahead else -self.length[j] * R[j][0]
            turned = np.zeros(3)
            turned[self.axis[j]] = rate[j] if ahead else -rate[j]
            if ahead:
                moved = np.zeros(3)
            else:  # the joint lies at the beginning of the link before
                moved = back @ cross(turned, offset)
                turned = back @ turned
            out[i, :3] = back @ (out[p, :3] + cross(out[p, 3:], offset)) + cross(v[i, 3:], moved) + cross(v[i, :3], turned)
            out[i, 3:] = back @ out[p, 3:] + cross(v[i, 3:], turned)
        return out

    def poses(self, theta):
        """Turning matrices to the base axes and places of the beginning of the links, seen from the origin of the robot."""
        _, turn, place, _ = self._links(theta, np.zeros(self.joints), np.zeros(6))
        return turn, place - self.middle

    def middles(self):
        """Places of the middle of every link in body axes, and their turning matrices."""
        turn, place = self.poses(self.inner[:self.joints])
        return place + 0.5 * self.length[:, None] * turn[:, :, 0], turn

    def levers(self, link, point):
        """Velocity of a point of a link for a rate of 1 rad/s of every joint, one row each, in body axes."""
        turn, place = self.poses(self.inner[:self.joints])
        m = np.arange(self.joints)
        return _crosses(self.beyond[link][:, None] * turn[m + 1, :, self.axis], point - place[1:])

    def motion(self, nu, theta, rate, water, down, actuator, path=None, pushed=None):
        """Acceleration of the base and of the joints. water: velocity of the water, down: unit vector, both in base axes. path: rate of
        the water velocity along the way of the robot, pushed: acceleration of the water itself, in base axes or None."""
        J, turn, _, a = self._links(theta, rate, nu)
        v, m = self._v, self.joints
        flow, below = water @ turn, down @ turn
        rel, w = v[:, :3] - flow, v[:, 3:]
        all_rel = np.concatenate([rel, w], 1)
        momentum = np.einsum('iab,ib->ia', self.total, all_rel)
        f = np.zeros((self.count, 6))
        f[:, :3] = _crosses(momentum[:, :3], w)
        f[:, 3:] = _crosses(momentum[:, :3], rel) + _crosses(momentum[:, 3:], w)
        # A constant current turns in the axes of a link that turns
        a = a.copy()
        a[:, :3] += _crosses(w, flow)
        # Drag
        f[:, 0] -= self.along * np.abs(rel[:, 0]) * rel[:, 0]
        f[:, 3] -= self.rolling * np.abs(w[:, 0]) * w[:, 0]
        side, heave = rel[:, 1:2] + self.x * w[:, 2:3], rel[:, 2:3] - self.x * w[:, 1:2]
        size = np.sqrt(side * side + heave * heave) * self.part * self.across[:, None]
        y, z = size * side, size * heave
        f[:, 1] -= y.sum(1)
        f[:, 2] -= z.sum(1)
        f[:, 4] += (self.x * z).sum(1)
        f[:, 5] -= (self.x * y).sum(1)
        # Weight and buoyancy
        weight = (self.mass_of * self.g)[:, None] * below
        lift = -(self.displaced * self.g)[:, None] * below
        if pushed is not None:
            f += np.einsum('iab,ib->ia', self.added[:, :, :3], path @ turn)
            lift = lift + self.displaced[:, None] * (pushed @ turn)
        f[:, :3] += weight + lift
        f[:, 3:] += _crosses(self.low, weight)
        f[:, 4] -= self.half * lift[:, 2]
        f[:, 5] += self.half * lift[:, 1]
        np.add.at(f, self.link_of, self.b * actuator[m:, None])
        f -= np.einsum('iab,ib->ia', self.total, a)
        load = np.einsum('iab,ia->b', J, f)
        load[6:] += actuator[:m]
        self.inverse = np.linalg.inv(np.einsum('iab,iac->bc', J, self.total @ J))
        self.J = J
        return self.inverse @ load

    def mobility(self, theta):
        """Inverse of the mass matrix of the base and the joints, with the added mass."""
        J = self._links(theta, np.zeros(self.joints), np.zeros(6))[0]
        return np.linalg.inv(np.einsum('iab,iac->bc', J, self.total @ J))

    def thruster_matrix(self, theta):
        """Force and moment on the base and torques of the joints for a thrust of 1 N of every thruster, one column each."""
        J = self._links(theta, np.zeros(self.joints), np.zeros(6))[0]
        return np.einsum('kab,ka->bk', J[self.link_of], self.b)

    def actuate(self, step, dt):
        self.actuator = self.lag.step(np.clip(self.command, -self.limit, self.limit), dt) * self.gain

    def acceleration(self, t, nu, position, R, ocean):
        v, local, grad = ocean.flow(position, t)
        m = self.joints
        x = self.motion(nu, self.inner[:m], self.inner[m:], R.T @ v, R[2], self.actuator, R.T @ (local + grad @ (R @ nu[:3])), R.T @ (local + grad @ v))
        self.Minv, self._own = self.inverse[:6, :6], x
        return x[:6]

    def inner_rate(self, nu, a):
        """a can contain pushes from outside on the base, which also move the joints."""
        x = self._own
        extra = a - x[:6]
        faster = x[6:] + self.inverse[6:, :6] @ np.linalg.solve(self.Minv, extra) if extra.any() else x[6:]
        return np.concatenate([self.inner[self.joints:], faster])

    def settle(self, inner):
        m = self.joints
        over = np.abs(inner[:m]) > self.max_joint
        if over.any():
            inner = inner.copy()
            inner[:m] = np.clip(inner[:m], -self.max_joint, self.max_joint)
            inner[m:][over & (inner[m:] * inner[:m] > 0.0)] = 0.0
        return inner
