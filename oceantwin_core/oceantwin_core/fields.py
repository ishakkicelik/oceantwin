"""Random fields of piles to test a planner: which share of them does it pass without a hit, how close, how much longer?

    oceantwin benchmark fields --model survey_boat --planner own_planner.py:MyPlanner
"""
from concurrent.futures import ProcessPoolExecutor

import numpy as np

from .scenario import run_scenario
from .vehicles import load_vehicle


def scenario(seed, model='survey_boat', planner=True):
    """A straight route of 100 s or 30 lengths through small platforms on piles. Another boat of the same kind crosses it halfway."""
    vehicle, rng = load_vehicle(model), np.random.default_rng(seed)
    if vehicle.cfg['type'] == 'rov':
        raise ValueError('the fields are for boats, ships and AUVs')
    L, B = (float(x) for x in vehicle.size[:2])
    speed = float(vehicle.cfg['control']['cruise_speed'])
    turning = speed / float(vehicle.cfg['control'].get('max_yaw_rate', 0.3))
    gap, long, side = max(4.5 * L, 6.0 * B, 0.5 * turning), max(100.0 * speed, 30.0 * L), max(0.4 * L, 1.1)  # between the piles, chosen
    piles = []
    for _ in range(2000):
        p = np.array([rng.uniform(5.0 * L, long), rng.uniform(-2.5 * gap, 2.5 * gap)])
        if all(np.hypot(*(p - q)) > gap for q in piles) and abs(p[0] - 0.5 * long) > 2.0 * L:
            piles.append(p)
    z = 0.0 if vehicle.on_surface else 6.0
    end, half = long + 0.75 * gap, 0.5 * long
    depth = max(15.0, 4.0 * getattr(vehicle, 'draft', 1.0))
    boat = {'name': 'boat', 'model': model, 'start': [0, 0, z], 'heading': 0, 'initial_speed': speed,
            'mission': {'type': 'follow', 'points': [[0, 0, z], [end, 0, z]]}}
    if planner:
        boat['planner'] = {'code': planner} if isinstance(planner, str) else planner
    way = float(np.sign(rng.uniform(-1, 1)))
    other = {'name': 'other', 'model': model, 'start': [half, -way * half, z], 'heading': 90 * way, 'initial_speed': speed,
             'mission': {'type': 'follow', 'points': [[half, -way * half, z], [half, way * 2 * half, z]]}}
    return {'name': f'field_{seed}', 'duration': round(1.6 * long / speed), 'seed': seed,
            'ocean': {'seabed_depth': depth, 'current': {'speed': 0.1 * speed, 'direction_to': float(rng.uniform(0, 360))}},
            'world': {'structures': [{'type': 'pier', 'from': [float(n - 0.5 * side), float(e)], 'to': [float(n + 0.5 * side), float(e)],
                                      'width': side, 'height': 1.2} for n, e in piles]}, 'vehicles': [boat, other]}


def run(job):
    seed, model, planner = job
    r = run_scenario(scenario(seed, model, planner))
    m, size = r.metrics['boat'], r.agents['boat'].sim.vehicle.size
    d = r.vehicles['boat']
    end = np.searchsorted(d['time'], m['finish_time_s']) if m['finish_time_s'] is not None else len(d['time'])
    way = float(np.sum(np.linalg.norm(np.diff(d['position'][:end + 1, :2], axis=0), axis=1)))
    return {'field': seed, 'pile_distance_min_m': m['structure_distance_min_m'], 'boat_distance_min_m': r.min_separation['distance_m'],
            'hit': bool(m['structure_distance_min_m'] <= 0.0 or m.get('contacts') or r.min_separation['distance_m'] < 0.5 * (size[0] + size[1])),
            'finish_time_s': m['finish_time_s'], 'way_m': way,
            'straight_m': float(np.linalg.norm(d['position'][min(end, len(d['time']) - 1), :2] - d['position'][0, :2]))}


def run_all(model='survey_boat', planner=True, count=20, workers=None):
    """Results of all fields, in their order."""
    with ProcessPoolExecutor(workers) as pool:
        yield from pool.map(run, [(seed, model, planner) for seed in range(1, count + 1)])
