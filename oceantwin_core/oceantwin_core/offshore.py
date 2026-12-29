"""The numbers that the designer of a platform asks for first, for a vehicle file of the type platform.

    study(name)       name of a vehicle, path of its file or its dictionary: weight, stability, stiffness of the mooring, natural periods, and the place at rest in wind and current with all line tensions
    response(name)    motion in regular waves, divided by the height of the wave

On the command line: oceantwin platform my_platform.yaml --wind 11.4 --current 0.5 --response

These are numbers for a first design and for tests of vehicles near a platform. They do not replace the calculations of a class society: the limits
of the method are in floating.py, and there are no safety factors in them.
"""
from concurrent.futures import ProcessPoolExecutor
from math import hypot, pi

import numpy as np

from .floating import Floater
from .mooring import Mooring
from .ocean import Current, Ocean, SeaState, WaveField, Wind, wave_number
from .simulator import Simulator
from .vehicles import load_config

MOTIONS = ('surge', 'sway', 'heave', 'roll', 'pitch', 'yaw')


def _platform(name, ocean=None, dt=0.05, depth=None, change=None):
    """The platform at rest with its lines. ocean: function of the depth of the water."""
    cfg = {**(name if isinstance(name, dict) else load_config(name)), **(change or {})}
    if cfg.get('type') != 'platform':
        raise ValueError(f"{cfg.get('name', name)} is no platform, its type is {cfg.get('type')}")
    depth = depth or cfg.get('depth')
    v = Floater(cfg)
    sim = Simulator(v, Ocean(seabed_depth=depth) if ocean is None else ocean(depth), dt)
    if cfg.get('mooring'):
        sim.mooring = Mooring({**cfg['mooring'], 'model': 'static'}, sim)
    return v, sim


def study(name, wind=0.0, current=0.0, direction=0.0, depth=None):
    """wind in m/s at a height of 10 m and current in m/s, both from the direction in degrees, 0 is ahead."""
    def sea(d):
        return Ocean(seabed_depth=d, wind=Wind(wind, direction) if wind else None, current=Current(current, direction + 180.0) if current else None)
    v, sim = _platform(name, sea, depth=depth)
    m = sim.mooring
    pull = np.zeros(6) if m is None else m.pull(np.zeros(3), np.zeros(3))
    v.hold(pull[2])
    lines = None if m is None else m.stiffness()
    out = {'name': v.name, 'depth_m': sim.ocean.seabed_depth, 'draft_m': float(v.draft), 'displacement_t': v.rho * v.volume / 1e3, 'mass_t': v.mass / 1e3,
           'ballast_t': v.ballast / 1e3, 'center_of_gravity_below_water_m': float(v.r_g[2]), 'center_of_buoyancy_below_water_m': float(v.center[2]),
           'metacentric_height_roll_m': float(v.gm), 'metacentric_height_pitch_m': float(v.gm_long), 'weight_out_of_balance_t': (v.rho * v.volume * v.g - v.weight - pull[2]) / v.g / 1e3}
    if m is not None:
        out['pull_of_lines_down_kN'] = float(pull[2]) / 1e3
        out['stiffness_of_lines'] = {'surge_kN_per_m': lines[0, 0] / 1e3, 'sway_kN_per_m': lines[1, 1] / 1e3, 'heave_kN_per_m': lines[2, 2] / 1e3, 'yaw_MNm_per_rad': lines[5, 5] / 1e6}
    out['upright'] = v.upright(lines)
    T = v.periods(lines)[0]
    out['natural_periods_s'] = {n: float(t) if np.isfinite(t) else None for n, t in zip(MOTIONS, T)}
    if wind or current:
        place, attitude = v.rest(np.zeros(3), 0.0, sim.ocean, m)
        out['at_rest'] = {'offset_m': hypot(place[0], place[1]), 'heave_m': float(place[2]), 'roll_deg': float(np.degrees(attitude[0])), 'pitch_deg': float(np.degrees(attitude[1]))}
        if v.turbine is not None:
            out['at_rest'].update(turbine_power_MW=v.turbine.power() / 1e6, turbine_thrust_kN=v.turbine.thrust / 1e3)
        sim.initial = place, np.array(attitude), np.zeros(6)
    if m is not None:
        sim.reset()
        out['lines'] = [{'name': q.name, 'tension_kN': float(m.tension[k, 0]) / 1e3, 'length_m': float(q.length),
                         'safety_factor': None if q.strength is None else float(q.strength / m.tension[k, 0])} for k, q in enumerate(m.lines)]
    return out


def regular(period, height, direction=0.0, depth=None):
    """One wave with the same height and period all the time."""
    w = WaveField([SeaState(hs=1.0, tp=period, direction_from=direction, spreading=0, components=1)], depth, seed=1)
    w.a[:], w.phase[:] = 0.5 * height, 0.0
    w.omega[:] = w.omega_e[:] = 2.0 * pi / period
    w.k = wave_number(w.omega, None if depth is None or not np.isfinite(depth) else depth)
    return w


def _one(job):
    name, T, height, direction, depth, cycles, deep = job
    v, sim = _platform(name, lambda d: Ocean(seabed_depth=d, waves=regular(T, height, direction, None if deep else d)), min(0.1, T / 60.0), depth)
    place, attitude = v.rest(np.zeros(3), 0.0, sim.ocean, sim.mooring)
    sim.initial = place, np.array(attitude), np.zeros(6)
    sim.reset()
    slow = v.periods(None if sim.mooring is None else sim.mooring.stiffness())[0]
    slow = [p for p in slow if np.isfinite(p) and 2.0 * T < p < cycles * T]  # free motions that are still in the record
    n = int(cycles * T / sim.dt)
    x, at = np.empty((n, 6)), v.r_g
    for k in range(n):
        sim.step()
        if sim.mooring is not None:
            sim.mooring.update()
        x[k] = *(sim.position + sim.R @ at - at), *np.degrees(sim.euler)
    t = (np.arange(n) + 1) * sim.dt
    use, w = t > 0.6 * cycles * T, 2.0 * pi / T
    A = np.column_stack([np.cos(w * t), np.sin(w * t), np.ones(n), t, *[f(2.0 * pi / p * t) for p in slow for f in (np.cos, np.sin)]])[use]
    c = np.linalg.lstsq(A, x[use], rcond=None)[0]
    return T, np.hypot(c[0], c[1]) / (0.5 * height)


def response(name, periods=(6.0, 8.0, 10.0, 12.0, 14.0, 16.0, 18.0, 20.0, 22.0, 25.0), height=2.0, direction=0.0, depth=None, cycles=30, workers=6, deep=False):
    """Motion of the center of gravity in regular waves without wind and current: m per m of wave amplitude, and degrees per m.

    The waves come from the direction in degrees, 0 is ahead. deep: waves that do not feel the ground, for a comparison with a deep tank or with a
    program for deep water. The lines keep the depth of the file. Every row of the result: period in s, surge, sway, heave, roll, pitch, yaw."""
    jobs = [(name, float(T), float(height), float(direction), depth, cycles, deep) for T in periods]
    for _, T, h, *_ in jobs:
        if h > 1.56 * T * T / 7.0:
            raise ValueError(f'a wave of {h:g} m with a period of {T:g} s breaks, use a smaller height')
    if workers > 1:
        with ProcessPoolExecutor(min(workers, len(jobs))) as pool:
            rows = list(pool.map(_one, jobs))
    else:
        rows = [_one(j) for j in jobs]
    return np.array([[T, *r] for T, r in rows])


__all__ = ['study', 'response', 'regular', 'MOTIONS']
