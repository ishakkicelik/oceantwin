"""Autopilots with one interface for all vehicle types.

    pilot = make_autopilot(vehicle)
    pilot.follow([(0, 0, 2), (50, 0, 2)])      # path or survey, points in NED
    pilot.go_to((10, 5, 3))                    # one point, then hold or loiter there
    pilot.keep_heading(1.57, speed=1.0, depth=5)
    pilot.keep_course(1.57, speed=1.0, depth=5)   # course over ground, not for an ROV
    pilot.set_velocity(surge, sway, heave, yaw_rate)
    command = pilot.update(state, dt)

A vehicle that can hover stops and holds its position at the end. An AUV circles around the
last point, and a USV returns to it when it drifts away. A ship with enough thrusters uses
dynamic positioning, and a ship with one propeller circles.
"""
from dataclasses import dataclass, field
from math import atan, atan2, exp, hypot, radians, sqrt, tan

import numpy as np

from .controllers import TrajectoryController
from .frames import cross, euler_from_rotation, jacobian, quaternion_from_rotation, rotation_from_euler, wrap
from .guidance import CourseFilter, LineOfSight, Loiter
from .trajectories import Flight, Hold, Reference, WaypointTrajectory


@dataclass
class State:
    """What the autopilot knows about the vehicle, in NED and FRD."""

    position: np.ndarray
    R: np.ndarray
    nu: np.ndarray
    nu_dot: np.ndarray = None

    @classmethod
    def of(cls, simulator):
        return cls(simulator.position, simulator.R, simulator.nu, simulator.nu_dot)


@dataclass
class Status:
    mode: str = 'idle'
    finished: bool = False
    waypoint: int = 0
    cross_track_error: float = 0.0
    distance_to_go: float = 0.0
    reference: np.ndarray = field(default_factory=lambda: np.zeros(6))


class Autopilot:
    velocity_timeout = 1.0  # s without a new velocity command before the vehicle holds

    def __init__(self, vehicle):
        self.vehicle, self.cfg = vehicle, vehicle.cfg.get('control', {})
        self.status = Status()
        self._request = ('idle', None)
        self._new = False
        self._age = 0.0
        self.efficiency = None  # set it to use the actuators that still work

    def _ask(self, mode, data=None):
        self._request, self._new = (mode, data), True

    def stop(self):
        """Switch all actuators off."""
        self._ask('idle')

    def hold(self):
        """Stay at the present position."""
        self._ask('hold')

    def go_to(self, point, yaw=None, speed=None):
        self._ask('go_to', (self._points([point])[0], yaw, speed))

    def follow(self, points, speed=None):
        points = self._points(points)
        if not points:
            raise ValueError('the path is empty')
        self._ask('follow', (points, speed))

    def keep_heading(self, heading, speed=None, depth=0.0):
        self._ask('heading', (float(heading), speed, float(depth)))

    def keep_course(self, course, speed=None, depth=0.0):
        """Course over ground. The heading is corrected for the drift by current and wind."""
        self._new = self._new or self.status.mode != 'course'
        self._request = ('course', (float(course), speed, float(depth)))

    def set_velocity(self, surge=0.0, sway=0.0, heave=0.0, yaw_rate=0.0):
        self._age = 0.0
        self._request = ('velocity', np.array([surge, sway, heave, yaw_rate], float))
        self._new = self._new or self.status.mode != 'velocity'

    @staticmethod
    def _points(points):
        out = [np.asarray(p, float) for p in points]
        if any(p.size not in (3, 4) or not np.all(np.isfinite(p)) for p in out):
            raise ValueError('every waypoint needs finite north, east and down values')
        return out

    def update(self, state, dt):
        mode, data = self._request
        if mode == 'velocity':
            self._age += dt
            if self._age > self.velocity_timeout:
                self.hold()
                mode, data = self._request
        if self._new:
            self._new = False
            self.status = Status(mode=mode)
            self._start(mode, data, state)
        if self.status.mode == 'idle':
            return np.zeros(self.vehicle.command.size)
        return self._control(state, data, dt)


class HoverAutopilot(Autopilot):
    """Trajectory tracking in six degrees of freedom for an ROV."""

    def __init__(self, vehicle, mode='pid_af_gc', integral_limit=(2.0, 2.0, 2.0, 2.0, 2.0, 1.0)):
        super().__init__(vehicle)
        self.controller = TrajectoryController(vehicle, mode, integral_limit=integral_limit)
        self.trajectory, self.time = Hold(np.zeros(6)), 0.0
        self.speed = self.cfg.get('cruise_speed', 0.4)
        self._pose = np.zeros(6)
        self._velocity = np.zeros(4)

    def _reset(self):
        self.controller.reset()

    def _start(self, mode, data, state):
        here = np.concatenate([state.position, euler_from_rotation(state.R)])
        if self.status.reference is None or mode == 'idle':
            self._reset()
        self.time = 0.0
        level = here.copy()
        level[3:5] = 0.0
        if mode == 'go_to':
            point, yaw, speed = data
            goal = [*point[:3], yaw] if yaw is not None else point
            self.trajectory = WaypointTrajectory(here, [goal], speed or self.speed)
        elif mode == 'follow':
            self.trajectory = WaypointTrajectory(here, data[0], data[1] or self.speed)
        elif mode == 'heading':
            heading, _, depth = data
            self.trajectory = WaypointTrajectory(here, [[here[0], here[1], depth, heading]], self.speed)
        elif mode == 'track':
            self.trajectory = data
        elif mode == 'velocity':
            self._pose, self._velocity = level, np.zeros(4)
        else:
            self.trajectory = Hold(level)

    def track(self, trajectory):
        """Follow any callable that returns a Reference for a time in s."""
        self._ask('track', trajectory)

    def _reference(self, data, dt):
        if self.status.mode != 'velocity':
            self.time += dt
            self.status.finished = self.time >= getattr(self.trajectory, 'duration', np.inf)
            return self.trajectory(self.time)
        old = self._velocity
        self._velocity = old + np.clip(data - old, -0.5 * dt, 0.5 * dt)
        J = jacobian(*self._pose[3:])
        body = np.array([*self._velocity[:3], 0.0, 0.0, self._velocity[3]])
        change = np.array([*(self._velocity - old)[:3], 0.0, 0.0, (self._velocity - old)[3]]) / dt
        rate = J @ body
        self._pose = self._pose + dt * rate
        acc = J @ change
        acc[:3] += np.cross([0.0, 0.0, self._velocity[3]], rate[:3])
        return Reference(self._pose.copy(), rate, acc)

    def _control(self, state, data, dt):
        ref = self._reference(data, dt)
        wrench = self.controller.update(ref, state.position, state.R, state.nu, state.nu_dot, dt)
        e = ref.eta[:3] - state.position
        self.status.reference = ref.eta
        self.status.cross_track_error = float(sqrt(e @ e))
        self.status.distance_to_go = float(np.linalg.norm(
            (self.trajectory.final if hasattr(self.trajectory, 'final') else ref.eta)[:3] - state.position)) \
            if self.status.mode != 'velocity' else 0.0
        return self.vehicle.allocate(wrench, self.efficiency)


class DroneAutopilot(HoverAutopilot):
    """Position and heading of a drone, also above a deck that moves.

    The controller is the geometric one of T. Lee, M. Leok and N. H. McClamroch, Geometric tracking control of a quadrotor UAV on SE(3),
    49th IEEE Conference on Decision and Control, 2010, pp. 5420-5425: the wanted acceleration gives the direction and size of the thrust,
    and the moments turn the drone to this direction. We added an integral part against the wind and a largest tilt.

        pilot.take_off(3.0)     # m, straight up, from the ground or from a deck
        pilot.land()            # on the deck that the entry deck describes, or on the ground without one

    A landing on a deck has these parts. Join: fly to a place above the deck and move with it. Descend to 1 m. Wait there until the deck
    is quiet. Touch: go down at 0.5 m/s against the deck, up again when the deck slides away. When the feet are on the deck, the rotors stop.
    """

    landing = {'height': 5.0, 'near': 1.0, 'descent': 1.0, 'touch': 0.5, 'error': 0.3, 'tilt_deg': 8.0, 'heave': 0.35, 'patience': 30.0}

    def __init__(self, vehicle, landing=None):
        """landing: changed values of the landing. height and near: m above the deck. descent and touch: m/s. error: largest horizontal
        distance in m at which it goes on. tilt_deg and heave (m/s): the deck is quiet below them. patience: s, after this it takes 1.5 times
        these limits."""
        Autopilot.__init__(self, vehicle)
        c = self.cfg
        self.trajectory, self.time = Hold(np.zeros(6)), 0.0
        self.speed = c['cruise_speed']
        self._pose, self._velocity = np.zeros(6), np.zeros(4)
        self.landing = {**self.landing, **(landing or {})}
        if set(self.landing) != set(DroneAutopilot.landing):
            raise ValueError(f'landing of {vehicle.name}: use {", ".join(DroneAutopilot.landing)}')
        self.deck = None  # position, velocity and rotation matrix of the deck and whether the drone sees it. The agent sets it
        self.part, self.gap, self.clock, self.tries = '', 0.0, 0.0, 0
        self.offset, self.drift, self.level, self.contact = np.zeros(2), np.zeros(2), None, 0.0
        self._reset()

    def _reset(self):
        self.integral = np.zeros(3)

    def _start(self, mode, data, state):
        here = np.array([*state.position, 0.0, 0.0, euler_from_rotation(state.R)[2]])
        c, self.time = self.cfg, 0.0
        if mode == 'idle':
            self._reset()
        elif mode in ('go_to', 'follow'):
            points, speed = ([[*data[0][:3], *([] if data[1] is None else [data[1]])]], data[2]) if mode == 'go_to' else data
            self.trajectory = Flight(here, points, speed or self.speed, c['max_yaw_rate'], acceleration=c['max_acceleration'])
        elif mode == 'heading':
            heading, _, depth = data
            self.trajectory = Flight(here, [[*here[:2], depth, heading]], self.speed, c['max_yaw_rate'], acceleration=c['max_acceleration'])
        elif mode == 'track':
            self.trajectory = data
        elif mode == 'velocity':
            self._pose, self._velocity = here, np.zeros(4)
        elif mode == 'course':
            self._pose, self._velocity = here, np.array([*(state.R @ state.nu[:3]), 0.0])
        elif mode in ('take_off', 'land'):
            self.trajectory = Hold(here)
            deck, velocity = self._deck(state)[:2]
            self.offset = here[:2] - deck[:2]
            self.drift = (state.R @ state.nu[:3])[:2] - velocity[:2]
            self.gap, self.level, self.clock, self.contact, self.tries = deck[2] - here[2] - self.vehicle.legs, None, 0.0, 0.0, 0
            self.part = 'up' if mode == 'take_off' else 'join'
        else:
            self.trajectory = Hold(here)

    def take_off(self, height=3.0):
        """Straight up to a height in m above the ground or the deck."""
        self._ask('take_off', float(height))

    def land(self):
        self._ask('land')

    ground = 0.0  # down coordinate of the ground for a landing without a deck, the agent sets it

    def _deck(self, state):
        if self.deck is not None:
            return self.deck
        return np.array([*(self.trajectory.eta[:2] if isinstance(self.trajectory, Hold) else state.position[:2]), self.ground]), np.zeros(3), np.eye(3), True

    slew = 2.0  # m/s^2, change of a wanted velocity

    @property
    def cruise(self):
        return self.speed

    def turn_rate_at(self, speed):
        """Turn rate in rad/s that the largest planned acceleration allows at a speed."""
        return min(self.cfg['max_acceleration'] / max(speed, 0.1), self.cfg['max_yaw_rate'])

    def _course(self, data, dt):
        """Fly with a course over ground, a speed and a height, the nose in the direction of the flight."""
        course, speed, down = data
        speed, c = self.speed if speed is None else speed, self.cfg
        old = self._velocity
        want = np.array([speed * np.cos(course), speed * np.sin(course), np.clip(down - self._pose[2], -2.0, 2.0),
                         np.clip(2.0 * wrap(course - self._pose[5]), -c['max_yaw_rate'], c['max_yaw_rate'])])
        change = want - old
        change[:3] *= min(1.0, self.slew * dt / max(sqrt(change[:3] @ change[:3]), 1e-9))
        self._velocity = old + change
        rate = np.array([*self._velocity[:3], 0.0, 0.0, self._velocity[3]])
        self._pose = self._pose + dt * rate
        return Reference(self._pose.copy(), rate, np.array([*(change[:3] / dt), 0.0, 0.0, 0.0]))

    def _reference(self, data, dt):
        if self.status.mode == 'course':
            return self._course(data, dt)
        if self.status.mode != 'velocity':
            return super()._reference(data, dt)
        old = self._velocity
        self._velocity = old + np.clip(data - old, -self.slew * dt, self.slew * dt)
        c, s = np.cos(self._pose[5]), np.sin(self._pose[5])
        turn = np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])
        rate = np.array([*(turn @ self._velocity[:3]), 0.0, 0.0, self._velocity[3]])
        self._pose = self._pose + dt * rate
        acceleration = np.zeros(6)
        acceleration[:3] = turn @ ((self._velocity - old)[:3] / dt + cross([0.0, 0.0, self._velocity[3]], self._velocity[:3]))
        return Reference(self._pose.copy(), rate, acceleration)

    def _above(self, state, data, dt):
        """Reference over a deck: the drone moves with it, at the height gap of its feet."""
        s, lim, c = self.status, self.landing, self.cfg
        place, velocity, R, seen = self._deck(state)
        self.clock += dt
        if self.level is None:
            self.level = place[2]
        self.level += (1.0 - exp(-dt / 5.0)) * (place[2] - self.level)
        # The distance to the middle of the deck goes to zero with a limited speed and acceleration
        goal = np.zeros(2) if self.part != 'up' else self.offset
        way = goal - self.offset
        far = hypot(*way)
        wanted = way * min(1.0, self.speed / max(far, 1e-9), sqrt(0.8 * c['max_acceleration'] / max(far, 1e-9)))
        change = (wanted - self.drift) / 0.5
        change *= min(1.0, c['max_acceleration'] / max(hypot(*change), 1e-9))
        self.drift = self.drift + dt * change
        self.offset = self.offset + dt * self.drift
        feet = place[2] - state.position[2] - self.vehicle.legs  # m, true height of the feet above the deck
        error = hypot(*(state.position[:2] - place[:2]))
        tilt, more = np.arccos(min(max(R[2, 2], -1.0), 1.0)), 1.0 if self.clock < lim['patience'] else 1.5
        sink = 0.0
        if self.part == 'up':
            sink = -1.0
            if self.gap >= data:
                s.finished = True
                sink = 0.0
        elif self.part == 'join':
            sink = min(max(self.gap - lim['height'], -1.5), 1.5 if error < 5.0 else 0.0)  # it goes down when it is over the deck
            if error < 2.0 * lim['error'] and self.gap < lim['height'] + 0.5 and seen:
                self.part = 'descend'
        elif self.part == 'descend':
            sink = lim['descent'] * min(1.0, max(self.gap - lim['near'], 0.0) / 1.0) if error < 2.0 * lim['error'] and seen else 0.0
            if self.gap < lim['near'] + 0.05:
                self.part, self.clock = 'wait', 0.0
        elif self.part == 'wait':
            if error < more * lim['error'] and tilt < more * radians(lim['tilt_deg']) and abs(velocity[2]) < more * lim['heave'] and seen:
                self.part, self.tries = 'touch', self.tries + 1
        elif self.part == 'touch':
            sink = lim['touch']
            if error > 2.0 * more * lim['error'] and feet > 0.15:
                self.part, self.clock = 'up_again', 0.0
            self.contact = self.contact + dt if feet < 0.03 else 0.0
            if self.contact >= 0.06:
                self.part, s.finished = 'down', True
        elif self.part == 'up_again':
            sink = -1.5
            if self.gap >= lim['near']:
                self.part, self.clock = 'wait', 0.0
        self.gap -= dt * sink
        if self.part == 'touch':
            self.gap = max(self.gap, -0.25)
        near = min(max((3.0 - self.gap) / 2.0, 0.0), 1.0)  # high above, the drone does not follow the heave of the deck
        eta = np.array([*(place[:2] + self.offset), self.level + near * (place[2] - self.level) - self.vehicle.legs - self.gap, 0.0, 0.0, self.trajectory.eta[5]])
        rate = np.array([*(velocity[:2] + self.drift), near * velocity[2] + sink, 0.0, 0.0, 0.0])
        return Reference(eta, rate, np.array([*change, 0.0, 0.0, 0.0, 0.0]))

    def _control(self, state, data, dt):
        v, c, s = self.vehicle, self.cfg, self.status
        if s.mode in ('take_off', 'land'):
            ref = self._above(state, data, dt)
        else:
            ref = self._reference(data, dt)
        s.reference = ref.eta
        e = ref.eta[:3] - state.position
        s.cross_track_error = float(sqrt(e @ e))
        final = self.trajectory.final if hasattr(self.trajectory, 'final') else ref.eta
        s.distance_to_go = float(np.linalg.norm(final[:3] - state.position)) if s.mode not in ('velocity', 'course') else 0.0
        if self.part == 'down' and s.mode == 'land':
            self._reset()
            return np.zeros(v.count)
        b = c['position']
        late = ref.rate[:3] - state.R @ state.nu[:3]
        if not (s.mode == 'take_off' and self.gap < 0.3):  # not while it stands on the ground
            self.integral = np.clip(self.integral + dt * c['integral'] * e, -5.0, 5.0)
        want = ref.acceleration[:3] + b * b * np.clip(e, -4.0, 4.0) + 2.0 * b * late + self.integral
        want[2] = min(max(want[2], -6.0), 5.0)
        flat, most = hypot(want[0], want[1]), (v.g - want[2]) * tan(radians(c['max_tilt_deg']))
        want[:2] *= min(1.0, most / max(flat, 1e-9))
        push = v.mass * (want - [0.0, 0.0, v.g])  # N, of the rotors in NED
        z = -push / sqrt(push @ push)
        yaw = ref.eta[5]
        y = cross(z, [np.cos(yaw), np.sin(yaw), 0.0])
        y /= sqrt(y @ y)
        wanted = np.column_stack([cross(y, z), y, z])
        E = wanted.T @ state.R
        error = 0.5 * np.array([E[2, 1] - E[1, 2], E[0, 2] - E[2, 0], E[1, 0] - E[0, 1]])
        w = state.nu[3:]
        slip = w - state.R.T @ [0.0, 0.0, ref.rate[5]]
        a, soft = c['attitude'], np.array([1.0, 1.0, 0.35])  # the yaw has little moment
        moment = v.inertia @ (-(soft * a) ** 2 * error - 2.0 * soft * a * slip) + cross(w, v.inertia @ w)
        thrust = max(0.0, -float(push @ state.R[:, 2]))
        return v.allocate(thrust, moment, self.efficiency)


class SnakeAutopilot(HoverAutopilot):
    """Place, heading and shape of a robot with joints, with the controllers and gains of SIMeelume.m (MSS).

    The base link follows the path. The joints turn to the shape, eight angles in rad, see bend(). The thrusters and the motors of
    the joints share the work, because a thrust far from the base also bends the robot.
    """

    def __init__(self, vehicle, shape=None):
        """shape: angles of the joints in degrees, or a list of [time in s, angles]."""
        Autopilot.__init__(self, vehicle)
        c, m = self.cfg, vehicle.joints
        self.trajectory, self.time = Hold(np.zeros(6)), 0.0
        self.speed = c['cruise_speed']
        self._pose, self._velocity = np.zeros(6), np.zeros(4)
        gains = [[np.asarray(c[prefix + k], float) for prefix in ('', 'joint_')] for k in ('kp', 'ki', 'kd', 'integral_limit')]
        self.kp, self.ki, self.kd, self.most = (np.concatenate(g) for g in gains)
        self.weight = 1.0 / sqrt(c['joint_weight'])
        self.joints = np.zeros(2 * m)  # angles and rates of the joints, the agent sets them. A real robot measures them
        self.wanted, self.clock = None, 0.0
        if shape is None:
            shape = [0.0] * m
        if not any(isinstance(x, (list, tuple)) for x in shape):
            shape = [[0.0, shape]]
        self.shapes = [(float(t), self._angles(np.radians(a))) for t, a in shape]
        self._reset()

    def _angles(self, angles):
        angles = np.asarray(angles, float)
        if angles.shape != (self.vehicle.joints,) or np.abs(angles).max() > self.vehicle.max_joint:
            raise ValueError(f'a shape of {self.vehicle.name} needs {self.vehicle.joints} angles up to {np.degrees(self.vehicle.max_joint):.0f} deg')
        return angles

    def bend(self, angles):
        """Go to a new shape. angles of the joints in rad."""
        self.shapes = [(-np.inf, self._angles(angles))]

    def _reset(self):
        self.integral = np.zeros(6 + self.vehicle.joints)

    def _control(self, state, data, dt):
        ref = self._reference(data, dt)
        v, c, m = self.vehicle, self.cfg, self.vehicle.joints
        self.clock += dt
        goal = next((a for t, a in reversed(self.shapes) if t <= self.clock), self.shapes[0][1])
        theta, rate = self.joints[:m], self.joints[m:]
        self.wanted = theta.copy() if self.wanted is None else self.wanted + (1.0 - exp(-dt / c['shape_time'])) * (goal - self.wanted)
        wanted = rotation_from_euler(*ref.eta[3:])
        e = quaternion_from_rotation(wanted.T @ state.R)
        way, ahead = ref.eta[:3] - state.position, state.R.T @ ref.rate[:3]
        error = np.concatenate([-state.R.T @ way, e[1:], theta - self.wanted])
        turning = state.R.T @ np.array([0.0, 0.0, ref.rate[5]])
        speed = np.concatenate([state.nu[:3] - ahead, state.nu[3:] - turning, rate])
        load = self.feedback(error, speed, theta, dt)
        limit = np.concatenate([np.full(6, c['max_wrench']), np.full(m, c['max_joint_torque'])])
        self.integral = np.clip(self.integral + dt * error, -self.most, self.most)
        self.status.reference = ref.eta
        self.status.cross_track_error = float(sqrt(way @ way))
        final = self.trajectory.final if hasattr(self.trajectory, 'final') else ref.eta
        self.status.distance_to_go = float(np.linalg.norm(final[:3] - state.position)) if self.status.mode != 'velocity' else 0.0
        return self.share(np.clip(load, -limit, limit), theta)

    def feedback(self, error, speed, theta, dt):
        """Force and moment on the base and torques of the joints for the state at the end of the step of the controller.

        The rate of a bent robot can change by 300 1/s with the gains of the MATLAB file, so a controller with the present state needs a
        step below 0.006 s. With the state at the end of the step it is stable for any step: J. Tan, K. Liu and G. Turk, Stable
        proportional-derivative controllers, IEEE Computer Graphics and Applications 31(4), 34-44, 2011. dt = 0 gives the PID of MSS.
        """
        damping = self.kd + dt * self.kp
        load = -self.kp * error - self.ki * self.integral - damping * speed
        if dt > 0.0:
            load = np.linalg.solve(np.eye(load.size) + dt * damping[:, None] * self.vehicle.mobility(theta), load)
        return load

    def share(self, load, theta):
        """Torques of the joints and thrusts that together give the force and moment on the base and the torques of the joints."""
        v, m = self.vehicle, self.vehicle.joints
        own = np.vstack([np.zeros((6, m)), self.weight * np.eye(m)])
        thrust = v.thruster_matrix(theta)
        if self.efficiency is not None:
            thrust = thrust * np.asarray(self.efficiency, float)[m:]
        out = np.linalg.pinv(np.hstack([own, thrust]), rcond=1e-9) @ load
        out[:m] *= self.weight
        return out


class ForwardAutopilot(Autopilot):
    """Common guidance of the AUV and the USV: course, speed and depth."""

    def __init__(self, vehicle):
        super().__init__(vehicle)
        c = self.cfg
        self.cruise = c['cruise_speed']
        self.path = self.loiter = self.filter = None
        self.heading, self.depth, self.speed = 0.0, 0.0, 0.0
        self.crab, self.turn_rate = 0.0, 0.0
        # Set from outside to avoid others on the way: change of course in rad and share of the speed.
        self.give_way, self.course, self.planned = (0.0, 1.0), 0.0, 0.0
        self.detour = None  # course over ground and speed instead of the path, see colregs.py
        self.halt = None  # place where a boat waits that gives way with the speed zero
        self._reset_integrals()

    def _reset_integrals(self):
        self.int_yaw = self.int_speed = 0.0

    def _start(self, mode, data, state):
        yaw = euler_from_rotation(state.R)[2]
        if self.filter is None or mode == 'idle':
            lag = self.cfg.get('turn_time')  # s, for large ships. The gain is that of a turn without overshoot
            self.filter = CourseFilter(yaw, max_rate=self.cfg.get('max_yaw_rate', 0.3), **({'lag': lag, 'gain': 0.25 / lag} if lag else {}))
            self._reset_integrals()
        self.path = self.loiter = None
        self.speed, self.depth = self.cruise, state.position[2]
        if mode in ('go_to', 'follow'):
            points, speed = ([data[0]], data[2]) if mode == 'go_to' else data
            self.speed = self.planned = speed or self.cruise
            self.give_way, self.detour, self.halt = (0.0, 1.0), None, None
            points = [state.position.copy(), *points]
            # Leave out the start when the vehicle is already at the first waypoint.
            if hypot(*(points[1] - points[0])[:2]) <= 1.05 * self.cfg['acceptance_radius']:
                points = points[1:]
            self.target = points[-1]
            if len(points) > 1:
                self.path = LineOfSight(points, self.cfg['lookahead'], self.cfg['acceptance_radius'],
                                        # The current estimate must be slower than the path following itself.
                                        gamma=min(0.001, 0.1 * self.speed / self.cfg['lookahead'] ** 2),
                                        turning_radius=self._turning_radius())
        elif mode == 'heading':
            self.heading, self.speed, self.depth = data[0], (self.cruise if data[1] is None else data[1]), data[2]
        elif mode == 'course':
            self.heading = yaw
        else:
            self.target = state.position.copy()
            self.heading = yaw

    def _turning_radius(self):
        return 1.2 * self.speed / self.filter.max_rate

    def _guide(self, state, data, dt):
        """Set the desired heading, speed and depth."""
        n, e, _ = state.position
        s = self.status
        self.turn_rate = 0.0
        # Angle between the heading and the course over ground, caused by current and wind.
        ground = state.R @ state.nu[:3]
        if hypot(ground[0], ground[1]) > 0.3:
            yaw = euler_from_rotation(state.R)[2]
            crab = np.clip(wrap(atan2(ground[1], ground[0]) - yaw), -0.8, 0.8)
            # A long ship drifts sideways in a turn. Its filter must be slower than the turn.
            lag = max(2.0, 1.5 * self.vehicle.size[0] / self.cruise)
            self.crab += (1.0 - exp(-dt / lag)) * (crab - self.crab)
        if s.mode == 'velocity':
            self.heading = wrap(self.heading + dt * data[3])
            self.speed = data[0]
            self.depth = self.depth + dt * data[2]
            if not self.vehicle.airborne:
                self.depth = max(0.0, self.depth)
        elif s.mode == 'course':
            self.heading = wrap(data[0] - self.crab)
            self.speed, self.depth = (self.cruise if data[1] is None else data[1]), data[2]
        elif s.mode in ('go_to', 'follow', 'hold'):
            if self.path is not None and not self.path.finished:
                course, self.depth = self.path.update(n, e, dt if self.detour is None else 0.0)
                s.waypoint, s.cross_track_error = self.path.index, self.path.cross_track
                s.distance_to_go = self.path.distance_to_go
                self.course = course
                if self.detour is None:
                    self.speed = self.give_way[1] * self.planned
                    self.heading = wrap(course + self.give_way[0] - self.crab)
                    self._give_way(state, dt)
                else:
                    self.speed = self.detour[1]
                    self.heading = wrap(self.detour[0] - self.crab)
            else:
                if s.mode != 'hold':
                    s.finished = True
                    self.speed = self.planned
                    s.distance_to_go = 0.0
                self._stay(state, dt)

    def _give_way(self, state, dt):
        """A boat that stops for another one keeps its place, or wind and current could push it into the other one."""
        if self.give_way[1] > 0.0 or 'hold_radius' not in self.cfg:
            self.halt = None
        elif self.halt is None:
            if state.nu[0] < 0.3:
                self.halt = state.position.copy()
        else:
            goal, error, self.target = self.target, self.status.cross_track_error, self.halt
            self._stay(state, dt)
            self.target, self.status.cross_track_error = goal, error

    def _stay(self, state, dt):
        raise NotImplementedError


class UsvAutopilot(ForwardAutopilot):
    """Heading and speed control of a twin-propeller USV."""

    def _stay(self, state, dt):
        """Return to the last point when the wind or the current pushes the vehicle away."""
        d = self.target[:2] - state.position[:2]
        distance = hypot(*d)
        self.status.cross_track_error = distance
        radius = self.cfg['hold_radius']
        if distance > radius:
            self.heading = atan2(d[1], d[0])
            aligned = max(0.0, np.cos(self.heading - euler_from_rotation(state.R)[2]))
            self.speed = min(self.cruise, 0.4 * distance) * aligned
        else:
            self.speed = 0.0

    def _control(self, state, data, dt):
        self._guide(state, data, dt)
        v, c = self.vehicle, self.cfg
        yaw, r, u = euler_from_rotation(state.R)[2], state.nu[5], state.nu[0]
        psi, rate = self.filter.update(self.heading, dt, self.turn_rate)
        self.status.reference = np.array([0.0, 0.0, 0.0, 0.0, 0.0, psi])
        m, w = v.mass_matrix[5, 5], c['yaw_bandwidth']
        e = wrap(psi - yaw)
        moment = m * (w ** 2 * e + 2.0 * w * (rate - r) + 0.1 * w ** 3 * self.int_yaw) + v.yaw_resistance(rate)
        mu, wu = v.mass_matrix[0, 0], c['speed_bandwidth']
        eu = self.speed - u
        force = mu * (2.0 * wu * eu + wu ** 2 * self.int_speed) + v.resistance(self.speed)
        # Steering has priority when a propeller saturates.
        top, low = v.k_fwd * v.n_max ** 2, -v.k_rev * v.n_min ** 2
        half = np.clip(moment / (2.0 * v.arm), -0.5 * (top - low), 0.5 * (top - low))
        mean = np.clip(force / 2.0, low + abs(half), top - abs(half))
        if abs(mean - force / 2.0) < 1e-9:
            self.int_speed += dt * eu
        if abs(e) < 0.35:
            self.int_yaw = float(np.clip(self.int_yaw + dt * e, -2.0, 2.0))
        return v.shaft_speed([mean + half, mean - half])


class AuvAutopilot(ForwardAutopilot):
    """Heading, depth and speed control of a torpedo-shaped AUV.

    The fin angles are scaled with the dynamic pressure, because the fins lose their
    effect at low speed.
    """

    def _reset_integrals(self):
        super()._reset_integrals()
        self.int_pitch = self.int_depth = 0.0

    def _stay(self, state, dt):
        if self.loiter is None:
            self.loiter = Loiter(self.target, self.cfg['loiter_radius'])
        self.depth = self.target[2]
        self.heading = wrap(self.loiter.update(*state.position[:2]) - self.crab)
        ground = state.R @ state.nu[:3]
        self.turn_rate = hypot(ground[0], ground[1]) / self.loiter.radius
        self.status.cross_track_error = self.loiter.cross_track
        if self.status.mode == 'hold':
            self.speed = self.cruise

    def _rpm(self, speed):
        """Propeller speed for a steady speed in still water."""
        v = self.vehicle
        drag = 0.5 * v.rho * v.area * v.cd0 * speed ** 2 + v.dl[0] * exp(-3.0 * speed) * speed
        lo, hi = 0.0, v.max_rpm
        for _ in range(30):
            mid = 0.5 * (lo + hi)
            thrust = (1.0 - v.prop['thrust_deduction']) * v.propulsion(mid, speed)[0]
            lo, hi = (mid, hi) if thrust < drag else (lo, mid)
        return 0.5 * (lo + hi)

    def _control(self, state, data, dt):
        self._guide(state, data, dt)
        v, c = self.vehicle, self.cfg
        _, pitch, yaw = euler_from_rotation(state.R)
        u, q, r = state.nu[0], state.nu[4], state.nu[5]
        speed = max(0.6, float(np.linalg.norm(state.nu[:3])))
        pressure = 0.5 * v.rho * speed ** 2 * v.fins['area'] * v.lever
        M = np.diag(v.mass_matrix)
        saturated = np.abs(v.command[:2]) >= 0.99 * v.max_angle

        psi, rate = self.filter.update(self.heading, dt, self.turn_rate)
        e, w = wrap(psi - yaw), c['yaw_bandwidth']
        # First-order (Nomoto) model of the turn: T dr/dt + r = K rudder.
        T, K = c['yaw_time_constant'] / speed, c['yaw_gain'] * speed
        rudder = (rate + T * (w ** 2 * e + 2.0 * w * (rate - r)) + 0.1 * w * self.int_yaw) / K

        dz = state.position[2] - self.depth
        limit = radians(c['max_pitch_deg'])
        if abs(dz) < c['depth_lookahead']:
            self.int_depth = float(np.clip(self.int_depth + 0.02 * dt * dz, -3.0, 3.0))
        pitch_d = float(np.clip(atan((dz + self.int_depth) / c['depth_lookahead']), -limit, limit))
        ep, wp = pitch_d - pitch, c['pitch_bandwidth']
        stiffness = v.weight * (v.r_g[2] - v.r_b[2])
        moment = M[4] * (wp ** 2 * ep - 2.0 * c['pitch_damping'] * wp * q + 0.1 * wp ** 3 * self.int_pitch) \
            + stiffness * np.sin(pitch_d) + v.dl[4] * q
        stern = -moment / (pressure * v.fins['stern_lift'])

        if not saturated[0]:
            self.int_yaw = float(np.clip(self.int_yaw + dt * e, -3.0, 3.0))
        if not saturated[1]:
            self.int_pitch = float(np.clip(self.int_pitch + dt * ep, -3.0, 3.0))
        want = max(0.0, self.speed)
        self.int_speed = float(np.clip(self.int_speed + dt * (want - u), -5.0, 5.0)) if want > 0 else 0.0
        rpm = self._rpm(want) + (300.0 * (want - u) + 60.0 * self.int_speed if want > 0 else 0.0)
        self.status.reference = np.array([0.0, 0.0, self.depth, 0.0, pitch_d, psi])
        return np.array([np.clip(rudder, -v.max_angle, v.max_angle), np.clip(stern, -v.max_angle, v.max_angle),
                         np.clip(rpm, 0.0, v.max_rpm)])


class PlaneAutopilot(ForwardAutopilot):
    """Course, height and airspeed of a fixed-wing aircraft, with the controllers and gains of SIMskywalkerX8.m (MSS).

    The speed of a mission is the airspeed. The course gives a roll angle, the height a pitch angle, and the airspeed the throttle. We
    added the roll angle that belongs to the known turn rate of the path, and the pitch angle of a climb along the path. At the end the aircraft circles around the last point.
    """

    wind = np.zeros(2)  # north and east in m/s where the aircraft is, the agent sets it. A real aircraft measures its airspeed

    def _reset_integrals(self):
        super()._reset_integrals()
        self.int_height, self.climb, self._height = 0.0, 0.0, None

    def _stay(self, state, dt):
        if self.loiter is None:  # a circle that the aircraft can also fly with the wind from behind
            fast = self.speed + sqrt(self.wind @ self.wind)
            self.loiter = Loiter(self.target, max(self.cfg['loiter_radius'], fast / self.turn_rate_at(fast)))
        AuvAutopilot._stay(self, state, dt)

    def turn_rate_at(self, speed):
        """Turn rate in rad/s with 0.8 of the largest sideward force, at a speed over ground in m/s."""
        return 0.8 * self.vehicle.g * tan(radians(self.cfg['max_roll_deg'])) / max(speed, 5.0)

    def _turning_radius(self):
        """For LineOfSight. With the wind from behind the circle over ground is wide."""
        def radius(*courses):
            speeds = []
            for a in courses:
                along = self.wind[0] * np.cos(a) + self.wind[1] * np.sin(a)
                speeds.append(along + sqrt(max(self.speed ** 2 - (self.wind @ self.wind - along ** 2), 0.0)))
            return max(speeds) / self.turn_rate_at(max(speeds))
        return radius

    def _control(self, state, data, dt):
        self._guide(state, data, dt)
        v, c = self.vehicle, self.cfg
        roll, pitch, yaw = euler_from_rotation(state.R)
        ground = state.R @ state.nu[:3]
        air = ground - [*self.wind, 0.0]
        wanted = min(max(self.speed, c['min_speed']), c['max_speed'])
        roll0, pitch0, _, _, trim = v.trim(wanted)
        over_ground = self.status.mode not in ('heading', 'velocity')
        self.filter.max_rate = self.turn_rate_at(hypot(ground[0], ground[1]))
        psi, rate = self.filter.update(wrap(self.heading + self.crab) if over_ground else self.heading, dt, self.turn_rate)
        e = wrap(psi - (atan2(ground[1], ground[0]) if over_ground else yaw))
        largest, change = radians(c['max_roll_deg']), radians(c['max_pitch_change_deg'])
        roll_d = roll0 + c['course'][0] * e + c['course'][1] * self.int_yaw + atan(hypot(ground[0], ground[1]) * rate / v.g)
        roll_d = min(max(roll_d, -largest), largest)
        low = state.position[2] - self.depth  # positive below the wanted height
        # Rate of the wanted height, without its jumps
        step = 0.0 if self._height is None else min(max((self.depth - self._height) / dt, -3.0), 3.0)
        self.climb, self._height = self.climb + (1.0 - exp(-dt / 1.0)) * (step - self.climb), self.depth
        more = c['altitude'][0] * low + c['altitude'][2] * (ground[2] - self.climb) + c['altitude'][1] * self.int_height - self.climb / wanted
        in_turn = pitch0 * (1.0 / np.cos(min(max(roll, -largest), largest)) - 1.0)
        pitch_d = pitch0 + in_turn + min(max(more, -change), change)
        elevator = 0.5 * (trim[0] + trim[1]) + c['pitch'][0] * (pitch - pitch_d) + c['pitch'][1] * state.nu[4]
        aileron = 0.5 * (trim[1] - trim[0]) + c['roll'][0] * (roll_d - roll) - c['roll'][1] * state.nu[3]
        slow = wanted - sqrt(air @ air)
        throttle = trim[2] + c['airspeed'][0] * slow + c['airspeed'][1] * self.int_speed
        self.int_yaw = min(max(self.int_yaw + dt * e, -1.5), 1.5)
        self.int_height = min(max(self.int_height + dt * low, -60.0), 60.0)
        self.int_speed = min(max(self.int_speed + dt * slow, -12.0), 12.0)
        self.status.reference = np.array([0.0, 0.0, self.depth, roll_d, pitch_d, psi])
        return v.limit([elevator - aileron, elevator + aileron, throttle])


class ShipAutopilot(ForwardAutopilot):
    """Path following and dynamic positioning of a ship with azimuth and tunnel thrusters and fixed propellers."""

    def _reset_integrals(self):
        super()._reset_integrals()
        self.int_position, self.station = np.zeros(3), None

    def _stay(self, state, dt):
        """Hold the last point and the heading at arrival. A boat with hold_radius returns to it instead."""
        if 'hold_radius' in self.cfg:
            UsvAutopilot._stay(self, state, dt)
            self.speed = min(self.speed, self._can_stop(self.status.cross_track_error))
            return
        yaw = euler_from_rotation(state.R)[2]
        if self.station is None:
            self.station, self.int_position = np.array([*self.target[:2], yaw]), np.zeros(3)
        self.status.cross_track_error = hypot(*(self.station[:2] - state.position[:2]))

    def _start(self, mode, data, state):
        super()._start(mode, data, state)
        self.station = None

    def _can_stop(self, way):
        """The largest speed from which a ship with fixed propellers and rudders stops within a distance, with half of its thrust astern."""
        v = self.vehicle
        return sqrt(v.astern * v.pull / v.mass_matrix[0, 0] * max(way, 0.0)) if hasattr(v, 'rudders') else np.inf

    def _guide(self, state, data, dt):
        super()._guide(state, data, dt)
        if self.path is not None and not self.path.finished:
            self.speed = min(self.speed, self._can_stop(self.status.distance_to_go))

    def slow(self, u):
        return abs(u) < 0.45 * self.vehicle.max_speed

    def allocate(self, surge, sway, moment, u):
        """Shaft speeds and azimuth angles for a wanted surge force, sway force and yaw moment.

        sway=None leaves the sway force free. Tunnel thrusters lose their effect at speed and
        are used below 45 % of the maximum speed only.
        """
        v = self.vehicle
        if hasattr(v, 'rudders'):
            return v.allocate(surge, moment, self.nu)
        x, y = v.thruster_position.T
        az, n = v.azimuth, v.count
        tunnel = (~v.main) & self.slow(u)
        columns, owner = [], []
        for i in np.flatnonzero(tunnel):
            columns.append([0.0, 1.0, x[i]])
            owner.append((i, 1))
        for i in np.flatnonzero(v.fixed):
            columns.append([1.0, 0.0, -y[i]])
            owner.append((i, 1))
        for i in np.flatnonzero(az):
            columns += [[1.0, 0.0, -y[i]], [0.0, 1.0, x[i]]]
            owner += [(i, 0), (i, 1)]
        weight = np.array([v.max_thrust[i] for i, _ in owner])
        B = np.array(columns).T * weight
        want = np.array([surge, 0.0 if sway is None else sway, moment])
        rows = [0, 2] if sway is None else [0, 1, 2]
        scale = np.array([1.0, 1.0, 1.0 / v.size[0]])[rows]
        f = np.linalg.pinv(B[rows] * scale[:, None]) @ (want[rows] * scale) * weight
        force = np.zeros((n, 2))
        for (i, axis), value in zip(owner, f):
            force[i, axis] = value
        thrust, angle = force[:, 1].copy(), v.angle.copy()
        for k, i in enumerate(np.flatnonzero(az)):
            fx, fy = force[i]
            size = hypot(fx, fy)
            thrust[i] = size
            if size < 0.002 * v.max_thrust[i]:
                continue
            a = atan2(fy, fx)
            if v.max_angle[k] < 3.0:  # steerable drive with a limited angle: reverse the propeller
                sign = 1.0 if fx >= 0 else -1.0
                a, thrust[i] = float(np.clip(atan2(sign * fy, abs(fx)), -v.max_angle[k], v.max_angle[k])), sign * size
            elif abs(wrap(a - angle[k])) > 2.0 and size < 0.3 * v.max_thrust[i]:  # do not turn around for a small force
                a, thrust[i] = wrap(a + np.pi), -size
            angle[k] = a
        return np.concatenate([v.rpm_for(thrust), angle])

    def _control(self, state, data, dt):
        self._guide(state, data, dt)
        self.nu = state.nu
        v, c = self.vehicle, self.cfg
        M = v.mass_matrix
        yaw, u, sway, r = euler_from_rotation(state.R)[2], state.nu[0], state.nu[1], state.nu[5]
        wy = c['yaw_bandwidth']
        if self.station is not None:
            d = self.station[:2] - state.position[:2]
            far = hypot(*d)
            limit = 3.0 * v.size[0] / max(far, 3.0 * v.size[0])
            e = np.array([d[0] * np.cos(yaw) + d[1] * np.sin(yaw), d[1] * np.cos(yaw) - d[0] * np.sin(yaw)]) * limit
            w, turn = c['position_bandwidth'], wrap(self.station[2] - yaw)
            self.status.reference = np.array([*self.station[:2], 0.0, 0.0, 0.0, self.station[2]])
            if far < v.size[0]:
                self.int_position += dt * np.array([*(state.R[:2, :2] @ e), turn])
            i = self.int_position
            back = np.array([i[0] * np.cos(yaw) + i[1] * np.sin(yaw), i[1] * np.cos(yaw) - i[0] * np.sin(yaw)])
            X = M[0, 0] * (w ** 2 * e[0] - 2.0 * w * u + 0.1 * w ** 3 * back[0])
            Y = M[1, 1] * (w ** 2 * e[1] - 2.0 * w * sway + 0.1 * w ** 3 * back[1])
            N = M[5, 5] * (wy ** 2 * turn - 2.0 * wy * r + 0.1 * wy ** 3 * i[2])
            return self.allocate(X, Y, N, u)
        psi, rate = self.filter.update(self.heading, dt, self.turn_rate)
        self.status.reference = np.array([0.0, 0.0, 0.0, 0.0, 0.0, psi])
        e, wu = wrap(psi - yaw), c['speed_bandwidth']
        eu = self.speed - u
        X = M[0, 0] * (2.0 * wu * eu + wu ** 2 * self.int_speed) + v.surge_resistance(self.speed)
        N = M[5, 5] * (wy ** 2 * e + 2.0 * c.get('yaw_damping', 1.0) * wy * (rate - r) + 0.1 * wy ** 3 * self.int_yaw) + v.dl[5] * rate
        if self.speed > 0.2 and v.max_angle.size and np.all(v.max_angle < 3.0):
            X = max(X, 0.03 * v.max_thrust[v.main].sum())  # keep water on the drive for steering
        if abs(X) < v.max_thrust[v.main].sum():
            self.int_speed += dt * eu
        if abs(e) < 0.35:
            self.int_yaw = float(np.clip(self.int_yaw + dt * e, -2.0 / wy, 2.0 / wy))
        # With the tunnel thrusters the ship also controls its sideways motion.
        Y = M[0, 0] * u * rate - M[1, 1] * 2.0 * wu * sway if self.slow(u) else None
        return self.allocate(X, Y, N, u)


class RudderAutopilot(ForwardAutopilot):
    """Heading and speed control of a ship with one propeller and one rudder."""

    def _stay(self, state, dt):
        if self.loiter is None:
            self.loiter = Loiter(self.target, self.cfg['loiter_radius'])
        self.heading = wrap(self.loiter.update(*state.position[:2]) - self.crab)
        ground = state.R @ state.nu[:3]
        self.turn_rate = hypot(ground[0], ground[1]) / self.loiter.radius
        self.status.cross_track_error = self.loiter.cross_track
        if self.status.mode == 'hold':
            self.speed = self.cruise

    def _rpm(self, speed):
        """Shaft speed for a steady speed in still water."""
        lo, hi = 1.0, self.vehicle.max_rpm
        for _ in range(30):
            mid = 0.5 * (lo + hi)
            lo, hi = (mid, hi) if self.vehicle.horizontal(speed, 0, 0, 0, 0, 0, mid)[0] < 0 else (lo, mid)
        return 0.5 * (lo + hi)

    def _control(self, state, data, dt):
        self._guide(state, data, dt)
        v, c = self.vehicle, self.cfg
        yaw, u, r = euler_from_rotation(state.R)[2], max(state.nu[0], 1.0), state.nu[5]
        psi, rate = self.filter.update(self.heading, dt, self.turn_rate)
        self.status.reference = np.array([0.0, 0.0, 0.0, 0.0, 0.0, psi])
        e, w = wrap(psi - yaw), c['yaw_bandwidth']
        T, K = c['yaw_time_constant'] / u, c['yaw_gain'] * u  # Nomoto model: T dr/dt + r = K rudder
        rudder = (rate + T * (w ** 2 * e + 2.0 * w * (rate - r)) + 0.1 * w * self.int_yaw) / K
        largest = radians(c['max_rudder_deg']) if 'max_rudder_deg' in c else v.max_rudder
        if abs(rudder) < largest:
            self.int_yaw = float(np.clip(self.int_yaw + dt * e, -0.5 / w, 0.5 / w))
        want = max(1.0, self.speed)
        return np.array([np.clip(rudder, -largest, largest),
                         np.clip(self._rpm(want) + 20.0 * (want - state.nu[0]), 5.0, v.max_rpm)])


class Moored(Autopilot):
    """A platform without engines: its lines hold it."""

    def _ask(self, mode, data=None):
        if mode not in ('idle', 'hold'):
            raise ValueError(f'{self.vehicle.name} is a platform without engines. Its mission can only be hold')
        super()._ask('idle')

    def _start(self, mode, data, state):
        self.status.reference = np.concatenate([state.position, euler_from_rotation(state.R)])


def make_autopilot(vehicle, **options):
    """Autopilot for the vehicle type. Options go to the class of that type."""
    if vehicle.kind == 'ship':
        return (RudderAutopilot if hasattr(vehicle, 'max_rudder') else ShipAutopilot)(vehicle, **options)
    return {'rov': HoverAutopilot, 'snake': SnakeAutopilot, 'usv': UsvAutopilot, 'auv': AuvAutopilot, 'plane': PlaneAutopilot, 'drone': DroneAutopilot, 'platform': Moored}[vehicle.kind](vehicle, **options)
