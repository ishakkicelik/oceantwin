"""Three controllers of an ROV in 180 runs: the MATLAB and Simulink study of the BlueROV2 Heavy, repeated with OceanTwin.

    oceantwin benchmark rov
    oceantwin benchmark rov --sea

A survey of 120 s and separate heave, roll and pitch maneuvers of 180 s, in calm water and in a steady current of 0.5 kn to the north-east.
The vehicle has no tether. The controllers are a PID, a PID with acceleration feedback (AF), and the same with gravity compensation (GC).
Each seed gives the simulated vehicle other added masses and other drag, up to 10 % away from the values that the controller and the
estimator know, and gives other sensor noise. The three controllers get the same vehicle and the same noise.

The noise comes from the generator of the Random Number block of Simulink with the seeds of the study. So every run can be compared with
the same run in Simulink, not only the mean of all runs.

With --sea the maneuvers run in the complete program instead: the vehicle finds its place with its own compass, gyroscope, pressure sensor,
Doppler log and USBL, in calm water, in the current, and in the current with waves of 0.5 m. Here every seed gives other sensor errors and
other waves, and the vehicle has the coefficients that the controller knows.
"""
from concurrent.futures import ProcessPoolExecutor
from functools import lru_cache
from math import log, sqrt

import numpy as np

from . import hydrodynamics as hd
from .controllers import TrajectoryController
from .estimation import RovEkf
from .frames import jacobian, wrap
from .ocean import Ocean
from .trajectories import TESTS, FixedPath
from .vehicles import load_vehicle

CONTROLLERS = {'pid': 'PID', 'pid_af': 'PID+AF', 'pid_af_gc': 'PID+AF+GC'}
SEEDS = range(20201, 20216)
PATHS = ('survey', 'maneuvers')
SEAS = {'calm': (0.0, 0.0), 'current': (0.5, 0.0), 'waves': (0.5, 0.5)}  # current in kn and significant height in m
PARTS = {'survey': {'full': (0.0, 120.0)}, 'maneuvers': {'full': (0.0, 180.0), 'heave': (0.0, 40.0), 'roll': (40.0, 100.0), 'pitch': (100.0, 160.0)}}
AXES = ('north_m', 'east_m', 'depth_m', 'roll_deg', 'pitch_deg', 'yaw_deg')
KNOT = 0.514444
ACCELERATION_NOISE = np.sqrt([0.0025] * 3 + [0.0004] * 3)

_integral = getattr(np, 'trapezoid', None) or np.trapz  # NumPy 1.26 of ROS 2 Jazzy has the old name


def random_number_block(seed, count):
    """The first numbers of the Random Number block of Simulink with mean 0 and variance 1."""
    high, sign = seed >> 16, seed & 32768
    s = ((((seed - (high << 16)) + sign) << 16) + sign + high) % 2 ** 32
    s = min(s, 2147483646) if s else 1144108930
    out = np.empty(count)
    for k in range(count):
        q = 2.0
        while q > 1.0:
            s = s * 16807 % 2147483647
            a = 2.0 * (s * 4.6566128752457969e-10) - 1.0
            s = s * 16807 % 2147483647
            b = 2.0 * (s * 4.6566128752457969e-10) - 1.0
            q = a * a + b * b
        out[k] = sqrt(-2.0 * log(q) / q) * a
    return out


@lru_cache(8)
def reference(kind, h=0.01):
    """The references of a path at every half step."""
    path = TESTS[kind]()
    return [path(0.5 * h * k) for k in range(2 * round(path.duration / h) + 3)]


def loop(plant, model, mode, kind, current=(0.0, 0.0), seed=None, h=0.01):
    """The closed loop of the Simulink model. plant: the simulated vehicle. model: name of the vehicle that the controller and the
    estimator know. seed: of the noise, None for none.

    The controller, the integral and the acceleration filter are continuous. The estimator runs at 20 Hz with the actuator force of the
    previous sample, and the thrusters at 50 Hz. Returns the time, the state (velocity, position, angles), the estimate, the thruster
    forces and the electrical power, every 0.02 s.
    """
    path = reference(kind, h)
    steps = (len(path) - 3) // 2
    sea = Ocean()
    sea.current.mean = np.asarray(current[:2], float)
    nominal = load_vehicle(model)
    controller, ekf = TrajectoryController(nominal, mode), RovEkf(load_vehicle(model))
    noise, shake = np.zeros((steps // 5 + 1, 12)), np.zeros((steps // 2 + 1, 6))
    if seed is not None:
        noise = np.column_stack([random_number_block(100 * seed + 1 + j, len(noise)) for j in range(12)]) * np.sqrt(np.diag(ekf.R))
        shake = np.column_stack([random_number_block(100 * seed + 21 + j, len(shake)) for j in range(6)]) * ACCELERATION_NOISE
    y = np.concatenate([np.zeros(6), path[0].eta, np.zeros(12)])  # state, integral, filtered acceleration
    memory, out = np.zeros(6), []

    def derivative(i, y, xhat, shaken):
        J = jacobian(*y[9:12])
        acc = plant.acceleration(0.5 * h * i, y[:6], y[6:9], J[:3, :3], sea)
        return np.concatenate([acc, J @ y[:6], controller.error(path[i], xhat[6:]), (acc + shaken - y[18:]) / controller.filter_time])

    for k in range(steps + 1):
        if k % 5 == 0:
            previous = memory
            xhat = ekf.step(y[:12] + noise[k // 5], previous, sea)
        if k % 2 == 0:
            plant.set_command(nominal.allocate(controller.wrench(path[2 * k], xhat[6:], xhat[:6], y[12:18], y[18:])))
        plant.actuate(k, h)
        if k % 5 == 0:
            memory = plant.tau
        if k % 2 == 0:
            out.append(np.concatenate([[k * h], y[:12], xhat, plant.forces, [plant.power]]))
        shaken = shake[k // 2]
        k1 = derivative(2 * k, y, xhat, shaken)
        k2 = derivative(2 * k + 1, y + h / 2 * k1, xhat, shaken)
        k3 = derivative(2 * k + 1, y + h / 2 * k2, xhat, shaken)
        k4 = derivative(2 * k + 2, y + h * k3, xhat, shaken)
        y = y + h / 6 * (k1 + 2 * k2 + 2 * k3 + k4)
    a = np.array(out)
    return a[:, 0], a[:, 1:13], a[:, 13:25], a[:, 25:-1], a[:, -1]


def vehicle(model, seed, cog_factor=1.0, more_buoyancy=0.0):
    """The simulated vehicle of a seed. cog_factor: distance of the center of gravity below the one of buoyancy, 1 as the controller
    thinks. more_buoyancy: in N."""
    v = load_vehicle(model)
    v.scale_hydrodynamics(0.9 + 0.2 * np.random.RandomState(seed).random_sample(18))  # the same numbers as mt19937ar of MATLAB
    v.r_g = v.r_g * [1.0, 1.0, cog_factor]
    v.MRB = hd.rigid_body_mass(v.mass, v.cfg['inertia'], v.r_g)
    v.buoyancy += more_buoyancy
    v._finish()
    return v


def run(job):
    """Results of one run. job: controller, seed, 'survey' or 'maneuvers', current in kn, and what vehicle() takes besides the seed."""
    mode, seed, kind, knots, model, *change = job
    flow = knots * KNOT * np.array([np.cos(np.pi / 4), np.sin(np.pi / 4)])
    t, x, _, force, power = loop(vehicle(model, seed, *change), model, mode, kind, flow, seed)
    error = np.array([q.eta for q in reference(kind)[:4 * len(t):4]]) - x[:, 6:]
    out = {'controller': mode, 'seed': seed, 'path': kind, 'current_kn': knots, 'peak_thruster_n': float(np.abs(force).max()),
           'energy_wh': float(_integral(power, t) / 3600.0), 'state': x[::25]}
    return out | parts(kind, t, error)


def parts(kind, t, error):
    """Root mean square of the error of each axis, for the whole run and for its parts."""
    out, error = {}, np.column_stack([error[:, :3], np.degrees(wrap(error[:, 3:]))])
    for part, (a, b) in PARTS[kind].items():
        i = (t > a - 1e-6) & (t < b + 1e-6)
        rms = np.sqrt(_integral(error[i] ** 2, t[i], axis=0) / (b - a))
        out[part] = dict(zip(AXES, rms.tolist())) | {'position_m': float(np.linalg.norm(rms[:3]))}
    return out


def run_at_sea(job):
    """Results of one run in the complete program. job: controller, seed and one of SEAS."""
    from .scenario import load_scenario, run_scenario
    mode, seed, sea = job
    knots, height = SEAS[sea]
    cfg = load_scenario('rov_maneuvers')
    cfg['seed'] = seed
    cfg['ocean']['current']['speed'] = knots * KNOT
    if height:
        cfg['ocean']['waves'] = {'hs': height, 'tp': 6.0, 'direction_from': 250.0}
    rov = cfg['vehicles'][0]
    rov['autopilot'] = {'mode': mode, 'integral_limit': None}  # the controllers of the study have no limit
    d = run_scenario(cfg).vehicles[rov['name']]
    path, t = FixedPath(rov['mission']['path'], rov['start']), d['time']
    # The autopilot looks one of its periods of 0.05 s ahead
    error = np.array([path(a + 0.05).eta for a in t]) - np.column_stack([d['position'], d['euler']])
    return {'controller': mode, 'seed': seed, 'sea': sea} | parts('maneuvers', t, error)


def run_all(seeds=15, model='bluerov2_heavy', workers=None, jobs=None):
    """All runs of the study in their order."""
    jobs = jobs or [(mode, seed, kind, knots, model) for kind in PATHS for knots in (0.0, 0.5) for mode in CONTROLLERS for seed in SEEDS[:seeds]]
    with ProcessPoolExecutor(workers) as pool:
        yield from pool.map(run, jobs)


def run_all_at_sea(seeds=5, workers=None):
    """The maneuvers in the complete program."""
    with ProcessPoolExecutor(workers) as pool:
        yield from pool.map(run_at_sea, [(mode, seed, sea) for sea in SEAS for mode in CONTROLLERS for seed in range(1, seeds + 1)])
