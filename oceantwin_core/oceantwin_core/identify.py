"""Compare an ROV model with a recording of the real vehicle, and find better coefficients from it.

    oceantwin identify drive.csv --model bluerov2_heavy                    # only compare
    oceantwin identify drive.csv --model bluerov2_heavy --fit my_rov.yaml  # find the coefficients and write a new vehicle file

The test      The model starts from the measured state and gets the recorded commands. After 1 s its velocity is compared with the
              measured one, then it starts again from the next measured state. A useful model is better than the plain assumption
              that the velocity stays as it is. The error is a robust standard deviation, from the median.
The search    Coefficients with the smallest error of these predictions, with the steps of Gauss and Newton and the damping of
              Levenberg and Marquardt (method of prediction errors, L. Ljung, System Identification: Theory for the User, 2nd ed.,
              1999, chapter 7). An error of more than 1.5 standard deviations counts linearly (P. J. Huber, 1964). A weak pull to
              the start values keeps a coefficient about which the recording says nothing.
The limits    The coefficients come from the first part of each recording, and the test uses only the rest. The mass is not
              changed, because the motion shows only the ratio of thrust and mass: if the mass is wrong, all found values are
              wrong by the same factor. Current is not included, so record in still water.
"""
from dataclasses import dataclass
from pathlib import Path

import numpy as np
import yaml

from .frames import rotation_from_euler

AXES = ('surge', 'sway', 'heave', 'roll', 'pitch', 'yaw')
UNITS = ('m/s',) * 3 + ('rad/s',) * 3
FLIP = np.diag([1.0, -1.0, -1.0])
PULL = np.r_[np.full(18, 1.0), 20.0, 0.03, 0.03, 0.05, 0.7, 0.7, 0.1]  # standard deviations of the start values, see Model


@dataclass
class Recording:
    """time in s, position north, east, down in m, attitude R (body to north, east, down), velocity nu in body axes (forward,
    starboard, down) in m/s and rad/s, command: force of each thruster in N as the model wants it."""
    time: np.ndarray
    position: np.ndarray
    R: np.ndarray
    nu: np.ndarray
    command: np.ndarray
    name: str = ''

    @property
    def dt(self):
        return float(np.median(np.diff(self.time)))

    def part(self, start, end):
        k = slice(int(start * len(self.time)), int(end * len(self.time)))
        return Recording(self.time[k], self.position[k], self.R[k], self.nu[k], self.command[k], self.name)


def read(path, vehicle, columns=None):
    """A recording from a CSV file with names in the first line.

    Without columns the file must look like those of `oceantwin run --save`. columns is a dictionary or a YAML file:
        time: t
        position: [x, y, z]
        angles: [phi, theta, psi]          # roll, pitch, yaw
        velocity: [u, v, w, p, q, r]
        commands: [u1, u2, u3, u4, u5, u6, u7, u8]
        axes: ros                          # east, north, up and forward, left, up. Default: ned
        degrees: false
        input: share                       # -1 to 1 of the pulse width. Default: force in N
        thruster: [2, 1, -4, -3, 6, -5, -8, 7]   # number in the model for each command, negative: turns the other way
    """
    with open(path, encoding='utf-8-sig') as f:
        names = [n.strip() for n in f.readline().split(',')]
    data = np.genfromtxt(path, delimiter=',', skip_header=1)
    c = {'time': 'time', 'position': ['north', 'east', 'down'], 'angles': ['roll', 'pitch', 'yaw'],
         'velocity': ['u', 'v', 'w', 'p', 'q', 'r'], 'commands': [f'{n}' for n in vehicle.command_names]}
    if columns is not None:
        given = columns if isinstance(columns, dict) else yaml.safe_load(Path(columns).read_text(encoding='utf-8'))
        unknown = set(given) - {*c, 'axes', 'degrees', 'input', 'thruster'}
        if unknown:
            raise ValueError(f'unknown entries {sorted(unknown)} for the columns')
        c.update(given)
    missing = [n for n in [c['time'], *c['position'], *c['angles'], *c['velocity'], *c['commands']] if n not in names]
    if missing:
        raise ValueError(f'{path} has no columns {missing}. It has {names}. Name them in a file, see `oceantwin identify --help`')
    take = lambda key: data[:, [names.index(n) for n in ([c[key]] if isinstance(c[key], str) else c[key])]]
    good = np.isfinite(take('velocity')).all(1) & np.isfinite(take('angles')).all(1)
    data = data[good]
    time, position, nu, u = take('time')[:, 0], take('position'), take('velocity'), np.nan_to_num(take('commands'))
    angles = np.radians(take('angles')) if c.get('degrees') else take('angles')
    R = np.array([rotation_from_euler(*a) for a in angles])
    if c.get('axes', 'ned') == 'ros':  # turning both frames by half a turn about x: x stays, y and z change their sign
        R, position, nu = FLIP @ R @ FLIP, position @ FLIP, np.hstack([nu[:, :3] @ FLIP, nu[:, 3:] @ FLIP])
    if u.shape[1] != vehicle.command.size:
        raise ValueError(f'{vehicle.name} needs {vehicle.command.size} commands')
    order = np.asarray(c.get('thruster', np.arange(1, u.shape[1] + 1)), int)
    if sorted(np.abs(order)) != list(range(1, u.shape[1] + 1)):
        raise ValueError('thruster must have every number once')
    command = np.zeros_like(u)
    for k, n in enumerate(order):
        i = abs(n) - 1
        if c.get('input', 'force') == 'share':
            vehicle.polarity[i] = np.sign(n)  # the table is not the same for both directions
            command[:, i] = np.sign(n) * vehicle.share[i] * vehicle.curve.force_at(1500.0 + 400.0 * np.clip(u[:, k], -1.0, 1.0))
        else:
            command[:, i] = np.sign(n) * u[:, k]
    return Recording(time, position, R, nu, command, Path(path).stem)


class Model:
    """The coefficients as one vector x:
    0-17   natural logarithm of the factor on added mass, linear and quadratic damping (6 each, they stay positive). Where the
           vehicle file has 0, the value is small (exp(x) - 1) instead, so x = 0 is always the vehicle as it is
    18     lift of the vehicle in water in N
    19-21  center of buoyancy relative to the center of gravity in m
    22-23  logarithm of the share of the thrust in the table, for the horizontal and the vertical thrusters
    24     how much lower the horizontal thrusters are than in the file, in m
    """

    def __init__(self, vehicle):
        if vehicle.kind != 'rov':
            raise ValueError('only ROVs with thrusters so far')
        v = self.vehicle = vehicle
        self.base = np.concatenate([np.diag(v.MA), v.dl, v.dq])
        small = np.concatenate([np.full(6, 1e-3), 0.025 * v.dq[:3], 0.1 * np.maximum(v.dq[3:], 0.1), np.full(6, 1e-3)])
        self.zero = self.base <= 0.0
        self.base = np.where(self.zero, small, self.base)
        self.x = np.zeros(25)
        self.x[18], self.x[19:22] = v.buoyancy - v.weight, v.r_b - v.r_g
        self.up = np.abs(v.thruster_axis[:, 2]) > 0.7
        for k, group in enumerate((~self.up, self.up)):
            self.x[22 + k] = np.log(v.share[group][0]) if group.any() else 0.0

    def parts(self, x):
        k = self.base * np.where(self.zero, np.maximum(np.exp(x[:18]) - 1.0, 0.0), np.exp(x[:18]))
        return k[:6], k[6:12], k[12:18], x[18], x[19:22], np.where(self.up, np.exp(x[23]), np.exp(x[22]))

    def places(self, x):
        """Of the thrusters from the body origin."""
        return self.vehicle.thruster_position + np.outer(~self.up, [0.0, 0.0, x[24]])

    def predict(self, x, w, every=None):
        """Velocities of all windows w at every so many steps, computed together. Only the last one without every."""
        v, (ma, dl, dq, lift, r_b, gain) = self.vehicle, self.parts(x)
        K, MA, h = np.vstack([v.thruster_axis.T, np.cross(self.places(x), v.thruster_axis).T]) * gain, np.diag(ma), w.dt
        Minv, buoyancy, r_b = np.linalg.inv(v.MRB + MA), v.weight + lift, r_b + v.r_g
        nu, R, out = w.start.copy(), w.R.copy(), []

        def rate(nu, down, tau):
            f = tau - coriolis(v.MRB + MA, nu) - (dl + dq * np.abs(nu)) * nu
            f[:, :3] -= lift * down
            f[:, 3:] += np.cross(v.r_g, v.weight * down) - np.cross(r_b, buoyancy * down)
            return f @ Minv.T
        for k in range(w.steps):
            tau, down = w.force[k] @ K.T, R[:, 2]
            middle = nu + 0.5 * h * rate(nu, down, tau)
            nu = nu + h * rate(middle, down - 0.5 * h * np.cross(middle[:, 3:], down), tau)
            R = R @ _rotations(h * middle[:, 3:])
            if (k + 1) % (every or w.steps) == 0:
                out.append(nu)
        return np.array(out)

    def file(self, x, name):
        """The entries of the vehicle file with the coefficients x."""
        v, (ma, dl, dq, lift, r_b, _) = self.vehicle, self.parts(x)
        cfg, short = dict(v.cfg), lambda q: [float(f'{a:.4g}') for a in q]
        cfg.update(name=name, added_mass=short(ma), linear_damping=short(dl), quadratic_damping=short(dq), buoyancy=round(float(v.weight + lift), 3),
                   center_of_buoyancy=[round(float(a), 5) for a in v.r_g + r_b], model=v.cfg.get('model', v.cfg['name']))
        cfg['thrusters'] = {**cfg['thrusters'], 'position': [[round(float(a), 4) for a in p] for p in self.places(x) - v.r_g],
                            'polarity': [int(p) for p in v.polarity],
                            'thrust_share': [round(float(np.exp(x[22])), 4), round(float(np.exp(x[23])), 4)]}
        return cfg


def coriolis(M, nu):
    """hydrodynamics.coriolis_force for many velocities."""
    q = nu @ M.T
    v, w, a, b = nu[:, :3], nu[:, 3:], q[:, :3], q[:, 3:]
    return np.hstack([np.cross(w, a), np.cross(v, a) + np.cross(w, b)])


def _rotations(v):
    a = np.linalg.norm(v, axis=1)[:, None, None]
    K = np.zeros((len(v), 3, 3))
    K[:, 0, 1], K[:, 0, 2], K[:, 1, 2] = -v[:, 2], v[:, 1], -v[:, 0]
    K = K - K.transpose(0, 2, 1)
    return np.eye(3) + np.sinc(a / np.pi) * K + 0.5 * np.sinc(a / (2.0 * np.pi)) ** 2 * K @ K


class Windows:
    """Many short pieces of a recording: state at the start, forces of the thrusters and true velocity."""

    def __init__(self, vehicle, recording, length=1.0, step=None, smooth=2):
        r, self.dt, self.name = recording, recording.dt, recording.name
        self.steps, step = max(2, round(length / self.dt)), max(1, round((step or length) / self.dt))
        half = min(smooth, self.steps // 4)  # mean over 5 lines against the noise of the measurement
        n = 2 * half + 1
        clean = np.apply_along_axis(lambda q: np.convolve(np.pad(q, half, 'edge'), np.ones(n) / n, 'valid'), 0, r.nu)
        # Pieces with a jump are left out: there the measuring system lost the vehicle for a moment.
        jump = np.r_[0.0, np.abs(np.diff(r.nu, axis=0)) @ np.array([1.0, 1.0, 1.0, 0.15, 0.15, 0.15])]
        bad = np.cumsum((jump > 0.5) | (np.r_[self.dt, np.diff(r.time)] > 1.5 * self.dt))
        i = np.arange(10, len(r.time) - self.steps - 10, step)
        self.all, i = len(i), i[bad[np.minimum(i + self.steps + 5, len(bad) - 1)] == bad[np.maximum(i - 5, 0)]]
        if len(i) == 0:
            raise ValueError(f'nothing in the recording {r.name} can be used')
        k = i[:, None] + np.arange(self.steps)
        self.start, self.R, self.force = clean[i], r.R[i], _forces(vehicle, r.command, self.dt)[k].transpose(1, 0, 2)
        self.true = clean[k + 1].transpose(1, 0, 2)

    def __len__(self):
        return len(self.start)


def _forces(vehicle, command, dt):
    """Forces on the vehicle after the table and the delay of the thrusters, without a share, as in vehicles.Rov.actuate."""
    v = vehicle
    wanted = v.polarity * v.curve.force_at(np.array([v.curve.pwm_for(v.polarity * c / v.share) for c in command]))
    keep, x, out = np.exp(-dt / v.lag.tau), np.zeros(command.shape[1]), np.empty_like(command)
    for k, w in enumerate(wanted):
        out[k] = x
        x = keep * x + (1.0 - keep) * w
    return out


def spread(error):
    """Standard deviation from the median, so that single bad measurements do not count."""
    return np.median(np.abs(error), axis=0) / 0.6745


def compare(model, x, windows):
    """Error of the model and of the assumption of a constant velocity after each piece."""
    return spread(model.predict(x, windows)[-1] - windows.true[-1]), spread(windows.start - windows.true[-1])


def fit(model, windows, steps=15, say=None):
    """Coefficients x for a list of Windows."""
    x0 = model.x.copy()
    scale = np.maximum(spread(np.concatenate([w.start - w.true[-1] for w in windows])), 1e-4)
    every = max(1, windows[0].steps // 10)

    def error(x):
        return np.concatenate([((model.predict(x, w, every) - w.true[every - 1::every]) / scale).ravel() for w in windows])
    count = sum(len(w) for w in windows)
    weight = 200.0 / (count * (windows[0].steps // every))  # neighbors in time are not independent: as if 200 pieces per number

    def cost(r, x):
        a = np.abs(r)
        return weight * np.where(a < 1.5, 0.5 * a * a, 1.5 * a - 1.125).sum() + 0.5 * (((x - x0) / PULL) ** 2).sum()
    x, damp = x0.copy(), 1.0
    r = error(x)
    now = cost(r, x)
    for step in range(steps):
        J = np.empty((len(r), len(x)))
        for j in range(len(x)):
            y = x.copy()
            d = 1e-5 if 19 <= j < 22 else 1e-4
            y[j] += d
            J[:, j] = (error(y) - r) / d
        w = weight * np.minimum(1.0, 1.5 / np.maximum(np.abs(r), 1e-9))
        A, g = (J.T * w) @ J + np.diag(PULL ** -2), (J.T * w) @ r + (x - x0) / PULL ** 2
        for _ in range(8):
            y = x - np.linalg.solve(A + damp * np.diag(np.diag(A)), g)
            ry = error(y) if np.abs(y[:18]).max() < 6.0 else np.full_like(r, np.inf)
            c = cost(ry, y) if np.isfinite(ry).all() else np.inf
            if c < now:
                break
            damp *= 4.0
        else:
            break
        better, x, r, now, damp = (now - c) / now, y, ry, c, damp / 5.0
        if say:
            say(step + 1, now)
        if better < 1e-4:
            break
    return x
