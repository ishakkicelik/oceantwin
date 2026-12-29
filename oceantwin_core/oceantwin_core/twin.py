"""Digital twin: the vehicle model runs next to the vehicle and explains the difference.

The twin receives the commands and the navigation data of a real or simulated vehicle. A
disturbance observer finds the force and moment that the model cannot explain. A Kalman
filter then divides it into the current, a change of weight or buoyancy, and a loss of
effect of each actuator. The drag grows with the square of the speed, so the filter needs a
good first value of the current: a search with the full model finds it before the filter
starts, as long as all actuators work. forecast() continues a mission from the present state, faster
than real time, with the estimated current and actuator condition.
"""
from copy import deepcopy
from dataclasses import dataclass

import numpy as np

from .frames import euler_from_rotation


@dataclass
class Diagnosis:
    current: np.ndarray            # north, east in m/s
    current_sigma: np.ndarray
    extra_weight: float            # N, positive when the vehicle is heavier than the model
    actuator_loss: np.ndarray      # 0 is healthy, 1 has no effect
    actuator_sigma: np.ndarray
    faulty: list                   # names of the actuators with a confirmed loss
    residual: np.ndarray           # body force and moment that the model does not explain


class DigitalTwin:
    LOSS, LOSS_RATE = 0.003, 5e-4  # variance of an actuator loss at the start and its growth per second (tuned)
    DRIFT = 30.0                   # s, how long an error of an unmeasured velocity lasts (assumed)

    def __init__(self, vehicle, ocean, bandwidth=None, threshold=0.3, confirm_time=3.0):
        """vehicle is a separate, healthy model. ocean supplies depth and density only.

        For a USV give the measured wind to update(), otherwise the wind looks like current.
        The bandwidth in rad/s must stay below the wave frequency. The controller works
        against the waves, and faster than that the wave force looks like a weak actuator.
        """
        if vehicle.kind not in ('rov', 'auv', 'usv'):
            raise ValueError('the digital twin supports ROVs, AUVs and twin-propeller USVs')
        self.vehicle = vehicle
        self.sea = type(ocean)(seabed_depth=ocean.seabed_depth, rho=ocean.rho)
        self.bandwidth = bandwidth or {'rov': 0.3, 'auv': 1.0, 'usv': 0.5}[vehicle.kind]
        self.threshold, self.confirm_time = threshold, confirm_time
        self.n = vehicle.command.size
        self.reset()

    def reset(self):
        n = self.n
        self.nu_hat, self.w = None, np.zeros(6)
        self.f1, self.f2 = np.zeros((6, n + 3)), np.zeros((6, n + 3))
        self.m1, self.m2 = np.zeros(2), np.zeros(2)  # the current of the model after the same filter
        self.started = False
        self.x = np.zeros(n + 3)           # losses, change of the current, extra weight
        self.P = np.diag([self.LOSS] * n + [0.25, 0.25, 25.0])
        self.variance = np.square(0.02 * np.diag(self.vehicle.mass_matrix) * np.array([1, 1, 1, 2, 2, 2]) + 1e-3)
        self.model_current, self.count = np.zeros(2), np.zeros(n)
        self.t, self._step = 0.0, 0

    def _force(self, position, R, nu, current):
        self.sea.current.mean = current
        return self.vehicle.mass_matrix @ self.vehicle.acceleration(0.0, nu, position, R, self.sea)

    def update(self, position, R, nu, command, dt, wind=None, substeps=5, velocity_sigma=0.0):
        """Use one set of navigation data. command is what was sent to the actuators.

        wind is the measured wind velocity, north and east, in the direction the air moves.
        velocity_sigma is the uncertainty of nu in m/s while no sensor measures the velocity, otherwise 0.
        An error of the velocity looks like current, so then the twin keeps the last current and does not
        blame an actuator for a force that such an error can explain.
        """
        v = self.vehicle
        if wind is not None:
            self.sea.wind.mean = np.asarray(wind, float)
        v.set_command(command)
        for _ in range(substeps):
            v.actuate(self._step, dt / substeps)
            self._step += 1
        self.t += dt
        if self.nu_hat is None:
            self.nu_hat = nu.copy()
            return
        M = v.mass_matrix
        force = self._force(position, R, nu, self.model_current)
        # Disturbance observer. w is the unexplained force after a second-order filter.
        b, e = self.bandwidth, nu - self.nu_hat
        self.nu_hat = self.nu_hat + dt * (np.linalg.solve(M, force + self.w) + 2.0 * b * e)
        self.w = self.w + dt * b * b * (M @ e)
        # The columns below go through the same filter before the regression.
        eps = 0.02
        H = np.column_stack([-v.actuator_wrenches(nu),
                             (self._force(position, R, nu, self.model_current + [eps, 0.0]) - force) / eps,
                             (self._force(position, R, nu, self.model_current + [0.0, eps]) - force) / eps,
                             # The draft of a USV is not measured, so its weight stays unknown.
                             np.concatenate([R[2] * (v.kind != 'usv'), np.zeros(3)])])
        self.m2 += dt * (b * b * (self.model_current - self.m1) - 2.0 * b * self.m2)
        self.m1 = self.m1 + dt * self.m2
        self.f2 += dt * (b * b * (H - self.f1) - 2.0 * b * self.f2)
        self.f1 = self.f1 + dt * self.f2
        if self.t < 5.0 / b:
            return
        if not self.started:
            self._search(position, R, nu, force)
        self._regress(dt, velocity_sigma)

    def _search(self, position, R, nu, force):
        """First value of the current: the best of many currents in the full model, then a few Newton steps."""
        n, H = self.n, self.f1
        # What the actuators and the weight can explain counts as noise with their first variances.
        S = np.diag(self.variance) + (H[:, :n] * self.LOSS) @ H[:, :n].T + 25.0 * np.outer(H[:, n + 2], H[:, n + 2])
        L = np.linalg.inv(np.linalg.cholesky(S))

        def rest(c):  # in standard deviations, with the first variance of the current
            return np.concatenate([L @ (self.w + force - self._force(position, R, nu, c)), 2.0 * c])

        grid = [np.zeros(2)] + [v * np.array([np.cos(a), np.sin(a)]) for v in np.arange(0.15, 1.6, 0.15)
                                for a in np.arange(16) * np.pi / 8.0]
        c = min(grid, key=lambda c: np.sum(rest(c) ** 2))
        for _ in range(5):
            e = rest(c)
            J = np.column_stack([(rest(c + d) - rest(c - d)) / 0.02 for d in 0.01 * np.eye(2)])
            new = c - np.linalg.lstsq(J, e, rcond=None)[0]
            if np.sum(rest(new) ** 2) >= np.sum(e ** 2):
                break
            c = new
        self.w = self.w + force - self._force(position, R, nu, c)
        self.model_current, self.m1, self.started = c.copy(), c.copy(), True

    def _regress(self, dt, velocity_sigma):
        n, H = self.n, self.f1
        self.P[np.diag_indices(n + 3)] += dt * np.array([self.LOSS_RATE] * n + [1e-5, 1e-5, 1e-2])
        # The current of the model moved a moment ago, but the filter still shows a part of the old one.
        y = self.w - H @ self.x - H[:, n:n + 2] @ (self.model_current - self.m1)
        self.variance += dt / 20.0 * (np.minimum(y * y, 25.0 * self.variance) - self.variance)
        # Neighboring samples are correlated by the filter, so each one counts less.
        noise = np.diag(self.variance * 2.0 / (self.bandwidth * dt))
        if velocity_sigma > 0.0:
            c = H[:, n:n + 2]
            noise = noise + 2.0 * self.DRIFT / dt * velocity_sigma ** 2 * c @ c.T
        S = H @ self.P @ H.T + noise
        K = np.linalg.solve(S, H @ self.P).T
        if self.t < 7.0 / self.bandwidth:
            K[:n] = 0.0  # first only the current and the weight
        self.x = self.x + K @ y
        self.P = self.P - K @ H @ self.P
        self.P = 0.5 * (self.P + self.P.T)
        move = self.x[n:n + 2].copy()
        self.model_current = self.model_current + move
        self.x[n:n + 2] -= move
        self.x[:n] = np.clip(self.x[:n], -0.2, 1.0)
        sigma = np.sqrt(np.diag(self.P)[:n])
        # A loss that all thrusters share is a model error or a low battery, not a fault.
        loss = self.x[:n] - (max(0.0, np.median(self.x[:n])) if n > 3 else 0.0)
        sure = (loss > self.threshold) & (loss > 4.0 * sigma)
        self.count = np.where(sure, self.count + dt, np.maximum(0.0, self.count - dt))
        self.count = np.minimum(self.count, 2.0 * self.confirm_time)

    @property
    def current(self):
        return self.model_current + self.x[self.n:self.n + 2]

    @property
    def diagnosis(self):
        n, sigma = self.n, np.sqrt(np.diag(self.P))
        faulty = [name for name, c in zip(self.vehicle.command_names, self.count) if c >= self.confirm_time]
        return Diagnosis(self.current.copy(), sigma[n:n + 2], float(self.x[n + 2]), self.x[:n].copy(),
                         sigma[:n], faulty, self.w.copy())

    @property
    def efficiency(self):
        """Actuator effect for the controller: only confirmed losses are used."""
        out = np.ones(self.n)
        confirmed = self.count >= self.confirm_time
        out[confirmed] = np.clip(1.0 - self.x[:self.n][confirmed], 0.0, 1.0)
        return out

    def forecast(self, state, autopilot, horizon, dt=0.02, control_period=0.1):
        """Run the mission of the autopilot ahead of time. Nothing in the twin changes.

        Returns time, position and distance error, and whether and when the mission ends.
        """
        from .autopilot import State
        from .simulator import Simulator
        vehicle, pilot = deepcopy(self.vehicle), deepcopy(autopilot)
        command = vehicle.command.copy()
        vehicle.efficiency = self.efficiency
        self.sea.current.mean = self.current.copy()
        sim = Simulator(vehicle, deepcopy(self.sea), dt, state.position, euler_from_rotation(state.R), state.nu)
        vehicle.set_command(command)
        every, rows, energy, finish = max(1, round(control_period / dt)), [], 0.0, None
        for k in range(int(horizon / dt)):
            if k % every == 0:
                command = pilot.update(State.of(sim), every * dt)
                rows.append([sim.t, *sim.position, pilot.status.cross_track_error])
                if pilot.status.finished:
                    finish = sim.t
                    break
            sim.step(command)
            energy += vehicle.power * dt
        rows = np.array(rows)
        return {'time': rows[:, 0], 'position': rows[:, 1:4], 'cross_track_error': rows[:, 4],
                'finished': finish is not None, 'finish_time': finish,
                'energy_wh': energy / 3600.0 if energy else None}
