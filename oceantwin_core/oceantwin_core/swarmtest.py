"""Hard test for swarms: many vehicles, a random sea, and members that fail without a warning.

    oceantwin benchmark swarm --runs 8

Every run has its own waves, wind, current, layout and failures, all from the number of the run. Boats share the lanes of a search area by
radio. Micro AUVs swim below them in formation with an acoustic link, where only one can talk at a time. A failed member drifts and says
nothing more. The boats see it on the radar up to 300 m, the AUVs with their sonar up to 15 m.

The judge looks at the true tracks:

gap      smallest free space between two hulls of a group, from the lines through their middle and the beam. Below zero is a collision.
         A contact that the simulator found (contact.py) is one, too. There the hulls have corners, so two boats can touch at a small gap
area     share of the search area that came within 0.6 lane spacings of a boat that still worked, on a grid of 2 m
"""
from concurrent.futures import ProcessPoolExecutor

import numpy as np

from .entries import dice
from .scenario import run_scenario

SPACING = 15.0  # m between the lanes of the boats


def scenario(seed, boats=12, auvs=24, length=150.0, duration=330):
    """length: of the lanes in m."""
    rng = dice(seed, 77)
    lanes = 2 * boats
    width = SPACING * (lanes - 1)
    waves, wind = float(rng.uniform(0.2, 1.0)), float(rng.uniform(0.0, 360.0))
    current, to = float(rng.uniform(0.0, 0.4)), float(rng.uniform(0.0, 360.0))

    def failures(count, most, end):
        who = rng.choice(count, size=int(rng.integers(1, most + 1)), replace=False)
        return [{'member': int(i), 'time': round(float(rng.uniform(20.0, end)), 1)} for i in who]
    return {'name': f'swarm_{seed}', 'duration': duration, 'dt': 0.04, 'seed': seed,
            'ocean': {'seabed_depth': 20, 'current': {'speed': current, 'direction_to': to}, 'surface_effects': True,
                      'waves': {'hs': waves, 'tp': 4.6 * waves ** 0.5 + 0.5, 'direction_from': wind},
                      'wind': {'speed': 4.0 + 6.0 * waves, 'direction_from': wind, 'gust': 1.0}},
            'swarms': [{'name': 'boat', 'model': 'survey_boat', 'count': boats, 'start': [-20.0, 0.5 * width, 0.0],
                        'formation': {'shape': 'line', 'spacing': 14.0}, 'behavior': 'coverage', 'link': {'type': 'radio'},
                        'mission': {'type': 'survey', 'corner': [0, 0], 'length': length, 'width': width, 'spacing': SPACING, 'depth': 0, 'speed': 2.2},
                        'failures': failures(boats, max(1, boats // 4), 0.45 * duration)},
                       {'name': 'auv', 'model': 'micro_auv', 'count': auvs, 'start': [0.0, 60.0, 7.0],
                        'formation': {'shape': str(rng.choice(['school', 'wedge', 'grid', 'circle'])), 'spacing': 7.0}, 'behavior': 'formation',
                        'link': {'type': 'acoustic'}, 'failures': failures(auvs, max(1, auvs // 4), 0.75 * duration),
                        'mission': {'type': 'follow', 'points': [[110, 60, 7], [140, 160, 8.5], [40, 190, 7]], 'speed': 1.0}}]}


def gap(p, e, q, f, size):
    """Free space in m between equal hulls at p and q, (n, 3), with the bow directions e and f. size: length and beam."""
    s = np.linspace(-0.5, 0.5, 17) * (size[0] - size[1])  # the ends are round
    points = p[:, None] + s[None, :, None] * e[:, None]
    along = np.clip(np.einsum('ijk,ik->ij', points - q[:, None], f), s[0], s[-1])
    return np.linalg.norm(points - q[:, None] - along[..., None] * f[:, None], axis=-1).min(1) - size[1]


def smallest_gap(agents, vehicles, failures=(), failed=False):
    """Smallest free space between two members, their names and the time. Two failed members drift without
    control, so they do not count here. failed=True gives the gap between those instead."""
    size, best = agents[0].sim.vehicle.size[:2], (np.inf, None, None, None)
    dead = {f['member']: f['time'] for f in failures}
    tracks = []
    for a in agents:
        d = vehicles[a.name]
        pitch, yaw = d['euler'][:, 1], d['euler'][:, 2]
        tracks.append((d['position'], np.column_stack([np.cos(pitch) * np.cos(yaw), np.cos(pitch) * np.sin(yaw), -np.sin(pitch)])))
    for i, (p, e) in enumerate(tracks):
        for j, (q, f) in enumerate(tracks[:i]):
            near = np.flatnonzero(np.linalg.norm(p - q, axis=1) < size[0] + size[1] + max(best[0], 0.0)) if np.isfinite(best[0]) else np.arange(len(p))
            near = near[(vehicles[agents[i].name]['time'][near] > max(dead.get(i, np.inf), dead.get(j, np.inf))) == failed]
            if near.size:
                g = gap(p[near], e[near], q[near], f[near], size)
                k = int(np.argmin(g))
                if g[k] < best[0]:
                    best = float(g[k]), agents[i].name, agents[j].name, float(vehicles[agents[i].name]['time'][near[k]])
    return best


def touched(agents, metrics, failures=()):
    """Whether a member that still worked touched another one, and whether two failed ones did, from the contacts of the simulator."""
    dead, place, out = {f['member']: f['time'] for f in failures}, {a.name: i for i, a in enumerate(agents)}, [False, False]
    for a in agents:
        for c in metrics[a.name].get('contacts', ()):
            if c['with'] in place:
                out[c['start_s'] > max(dead.get(place[a.name], np.inf), dead.get(place[c['with']], np.inf))] = True
    return tuple(out)


def searched(swarm, vehicles, failures):
    """Share of the search area that a working boat has passed."""
    lanes = np.array([[q[:2] for q in lane] for lane in swarm.lanes])
    low, high = lanes.min((0, 1)), lanes.max((0, 1))
    n, e = np.meshgrid(np.arange(low[0] + 1.0, high[0], 2.0), np.arange(low[1] - 0.5 * SPACING + 1.0, high[1] + 0.5 * SPACING, 2.0))
    cells, seen = np.column_stack([n.ravel(), e.ravel()]), np.zeros(n.size, bool)
    dead = {f['member']: f['time'] for f in failures}
    for i, a in enumerate(swarm.agents):
        d = vehicles[a.name]
        p = d['position'][d['time'] <= dead.get(i, np.inf), :2][::5]
        for part in np.array_split(p, max(1, len(p) // 200)):
            open_ = np.flatnonzero(~seen)
            seen[open_] = np.any(np.sum((cells[open_, None] - part[None]) ** 2, -1) < (0.6 * SPACING) ** 2, axis=1)
    return float(seen.mean())


def run(job):
    cfg = scenario(*job)
    r = run_scenario(cfg)
    out = {'run': job[0], 'waves_m': cfg['ocean']['waves']['hs'], 'current_m_s': cfg['ocean']['current']['speed']}
    for s, c in zip(r.swarms, cfg['swarms']):
        g, a, b, t = smallest_gap(s.agents, r.vehicles, c['failures'])
        drift = smallest_gap(s.agents, r.vehicles, c['failures'], failed=True)[0]
        m, (hit, hit_failed) = r.swarm_metrics[s.name], touched(s.agents, r.metrics, c['failures'])
        out[s.name] = {'members': s.count, 'failed': m['lost_members'], 'gap_min_m': g, 'closest': [a, b, t], 'collision': bool(g < 0.0 or hit),
                       'gap_failed_m': drift if np.isfinite(drift) else None, 'contact_failed': bool(drift < 0.0 or hit_failed),
                       'messages_delivered': m['messages_delivered'], 'finish_time_s': m['finish_time_s']}
        if s.lanes:
            out[s.name].update(lanes_done=m['lanes_done'], area=searched(s, r.vehicles, c['failures']))
        else:
            out[s.name].update(shape=c['formation']['shape'], formation_error_rms_m=m.get('formation_error_rms_m'))
    return out


def run_all(count=8, boats=12, auvs=24, workers=None):
    """Results of all runs, in their order."""
    with ProcessPoolExecutor(workers) as pool:
        yield from pool.map(run, [(seed, boats, auvs) for seed in range(1, count + 1)])
