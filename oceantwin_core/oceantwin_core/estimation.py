"""Extended Kalman filter for an ROV with the full nonlinear vehicle model."""
import numpy as np

from .frames import jacobian, wrap


class RovEkf:
    """EKF with the state (body velocity, position, Euler angles) at 20 Hz.

    The measurement is the full state with noise. The water velocity is an input. The
    filter uses the nominal vehicle, so the center of gravity in the vehicle file affects
    the attitude estimate as well as the controller.
    """

    R = np.diag([0.0016] * 3 + [0.0009] * 3 + [0.0225, 0.0225, 0.0064] + [0.00274] * 3)
    Q = np.diag([1e-4] * 6 + [1e-5] * 6)

    def __init__(self, vehicle, dt=0.05):
        self.vehicle, self.dt = vehicle, dt
        self.x, self.P = None, 0.01 * np.eye(12)

    def _derivative(self, x, tau, sea):
        J = jacobian(*x[9:])
        self.vehicle.tau = tau
        return np.concatenate([self.vehicle.acceleration(0.0, x[:6], x[6:9], J[:3, :3], sea), J @ x[:6]])

    def step(self, z, tau, sea):
        """Fuse one measurement. tau is the body force since the last call."""
        if self.x is None:
            self.x = np.array(z, float)
            return self.x.copy()
        f0, eps = self._derivative(self.x, tau, sea), 1e-6
        A = np.empty((12, 12))
        for j in range(12):
            d = np.zeros(12)
            d[j] = eps
            A[:, j] = (self._derivative(self.x + d, tau, sea) - f0) / eps
        F = np.eye(12) + self.dt * A
        x = self.x + self.dt * f0
        P = F @ self.P @ F.T + self.Q
        innovation = z - x
        innovation[9:] = wrap(innovation[9:])
        K = np.linalg.solve((P + self.R).T, P.T).T
        H = np.eye(12) - K
        P = H @ P @ H.T + K @ self.R @ K.T
        self.x, self.P = x + K @ innovation, 0.5 * (P + P.T)
        return self.x.copy()
