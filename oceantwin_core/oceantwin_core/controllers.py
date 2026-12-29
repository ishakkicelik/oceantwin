"""6-DOF trajectory controller for vehicles that are fully actuated."""
import numpy as np

from .frames import euler_from_rotation, euler_rate_matrix, jacobian, rotation_from_euler, wrap
from .hydrodynamics import coriolis_force

MODES = {'pid': (False, False), 'pid_gc': (False, True), 'pid_af': (True, False), 'pid_af_gc': (True, True)}


class TrajectoryController:
    """Nonlinear PID with acceleration feedback (AF) and gravity compensation (GC).

    AF adds a share of the inertia to the closed loop. GC cancels the modeled weight and
    buoyancy. It helps when the center of gravity is known, and it can make the attitude
    error larger when it is not.
    """

    def __init__(self, vehicle, mode='pid_af_gc', bandwidth=None, integral_limit=None):
        if mode not in MODES:
            raise ValueError(f'mode must be one of {sorted(MODES)}')
        cfg = vehicle.cfg.get('control', {})
        self.vehicle, self.mode = vehicle, mode
        self.af, self.gc = MODES[mode]
        w = np.asarray(bandwidth if bandwidth is not None else cfg.get('bandwidth', [1, 1, 1, 2, 2, 2]), float)
        m = np.diag(vehicle.mass_matrix)
        z = vehicle.weight * vehicle.r_g[2] - vehicle.buoyancy * vehicle.r_b[2]
        stiffness = np.array([0.0, 0.0, 0.0, z, z, 0.0])
        a = 0.2 * w
        self.ka = cfg.get('acceleration_feedback', 0.25) * m if self.af else np.zeros(6)
        me = m + self.ka
        self.kp = me * (w ** 2 + 2.0 * w * a + stiffness / m) - (0.0 if self.gc else 1.0) * stiffness
        self.kd = me * (2.0 * w + a) - vehicle.dl
        self.ki = me * a * w ** 2
        self.filter_time = cfg.get('acceleration_filter', 0.25)
        self.integral_limit = None if integral_limit is None else np.asarray(integral_limit, float)
        self.reset()

    def reset(self):
        self.integral, self.acceleration = np.zeros(6), np.zeros(6)

    def error(self, ref, eta):
        e = ref.eta - eta
        e[3:] = wrap(e[3:])
        return e

    def wrench(self, ref, eta, nu, integral=None, acceleration=None):
        """Body force and moment for the reference and the present state."""
        z = self.integral if integral is None else integral
        af = self.acceleration if acceleration is None else acceleration
        J = jacobian(*eta[3:])
        e = self.error(ref, eta)
        tau = J.T @ (self.kp * e + self.ki * z + self.kd * (ref.rate - J @ nu)) - self.ka * af
        if self.gc:
            tau = tau + self.vehicle.restoring(J[:3, :3])
        ff, acc = self.feedforward(ref, J[:3, :3])
        return tau + ff + self.ka * acc

    def feedforward(self, ref, R):
        """Force that moves the nominal vehicle along the reference in still water."""
        v = self.vehicle
        Rd = rotation_from_euler(*ref.eta[3:])
        T = euler_rate_matrix(*ref.eta[3:5])
        nu = np.concatenate([Rd.T @ ref.rate[:3], np.linalg.solve(T, ref.rate[3:])])
        # d(nu)/dt from the derivative of the rotation and of the Euler rate matrix.
        phi, theta = ref.eta[3:5]
        dphi, dtheta = ref.rate[3:5]
        cf, sf, ct, st = np.cos(phi), np.sin(phi), np.cos(theta), np.sin(theta)
        dT = np.array([[0.0, cf * st / ct * dphi + sf / ct ** 2 * dtheta, -sf * st / ct * dphi + cf / ct ** 2 * dtheta],
                       [0.0, -sf * dphi, -cf * dphi],
                       [0.0, cf / ct * dphi + sf * st / ct ** 2 * dtheta, -sf / ct * dphi + cf * st / ct ** 2 * dtheta]])
        acc = np.concatenate([Rd.T @ ref.acceleration[:3] - np.cross(nu[3:], nu[:3]),
                              np.linalg.solve(T, ref.acceleration[3:] - dT @ nu[3:])])
        force = (v.MRB + v.MA) @ acc + coriolis_force(v.MRB, nu) + coriolis_force(v.MA, nu) \
            + (v.dl + v.dq * np.abs(nu)) * nu
        Q = R.T @ Rd
        return (np.concatenate([Q @ force[:3], Q @ force[3:]]),
                np.concatenate([Q @ acc[:3], Q @ acc[3:]]))

    def update(self, ref, position, R, nu, nu_dot, dt):
        """One step of the sampled controller. Returns the body force and moment."""
        eta = np.concatenate([position, euler_from_rotation(R)])
        if self.af and nu_dot is not None:
            a = 1.0 - np.exp(-dt / self.filter_time)
            self.acceleration = self.acceleration + a * (nu_dot - self.acceleration)
        tau = self.wrench(ref, eta, nu)
        self.integral = self.integral + dt * self.error(ref, eta)
        if self.integral_limit is not None:
            self.integral = np.clip(self.integral, -self.integral_limit, self.integral_limit)
        return tau
