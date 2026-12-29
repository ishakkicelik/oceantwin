"""The 22 encounters of Imazu (1987), the usual test for methods that avoid collisions.

    oceantwin view imazu_07                                   # one of them, 01 to 22
    oceantwin benchmark imazu                                 # all of them, with the method of OceanTwin
    oceantwin benchmark imazu --avoid my_avoidance.py:Mine    # with your own

The own ship goes north. All ships would meet at the point (0, 0) if nobody did anything. The other ships keep course and
speed, also when the rules say that they have to give way, so the own ship must sometimes act for them.

Positions and courses: table D.1 of M. Waltz and O. Okhrin (2023), Spatial-temporal recurrent reinforcement learning for
autonomous ships, arXiv 2211.01004, after Sawada et al. (2021) and Zhai et al. (2022). The table is for one kind of ship. Here
the distances are scaled so that every ship has about the same number of its own turning times until the meeting.

The table has 22 numbers but only 20 different starts: 5 and 8 are the same, and so are 15 and 22. A second published table,
table 1 of arXiv 2402.06291, has the same pairs, apart from single signs and angles that look like misprints. We could not read
the thesis of Imazu itself, so we keep the published numbers and do not invent a difference.
"""
import re

import numpy as np

RANGE = 6.009  # distance of the ships from the meeting point in the table, in nautical miles
# course in degrees, north, east in nautical miles
TABLE = {
    1: [(180, 6.009, 0.000)],
    2: [(-90, 0.000, 6.009)],
    3: [(0, -2.337, 0.000)],
    4: [(45, -4.249, -4.249)],
    5: [(180, 6.009, 0.000), (-90, 0.000, 6.009)],
    6: [(-10, -5.918, 1.043), (-45, -4.249, 4.249)],
    7: [(0, -2.337, 0.000), (-45, -4.249, 4.249)],
    8: [(180, 6.009, 0.000), (-90, 0.000, 6.009)],
    9: [(-30, -5.204, 3.004), (-90, 0.000, 6.009)],
    10: [(-90, 0.000, 6.009), (15, -5.804, -1.555)],
    11: [(90, 0.000, -6.009), (-30, -5.204, 3.004)],
    12: [(180, 6.009, 0.000), (-45, -4.249, 4.249), (-10, -5.918, 1.043)],
    13: [(180, 6.009, 0.000), (10, -5.918, -1.043), (45, -4.249, -4.249)],
    14: [(-10, -5.918, 1.043), (-45, -4.249, 4.249), (-90, 0.000, 6.009)],
    15: [(0, -2.337, 0.000), (-45, -4.249, 4.249), (-90, 0.000, 6.009)],
    16: [(45, -4.249, -4.249), (90, 0.000, -6.009), (-90, 0.000, 6.009)],
    17: [(0, -2.337, 0.000), (10, -5.918, -1.043), (-45, -4.249, 4.249)],
    18: [(-135, 4.249, 4.249), (-15, -5.804, 1.555), (-30, -5.204, 3.004)],
    19: [(15, -5.804, -1.555), (-15, -5.804, 1.555), (-135, 4.249, 4.249)],
    20: [(0, -2.337, 0.000), (-15, -5.804, 1.555), (-90, 0.000, 6.009)],
    21: [(-15, -5.804, 1.555), (15, -5.804, -1.555), (-90, 0.000, 6.009)],
    22: [(0, -2.337, 0.000), (-45, -4.249, 4.249), (-90, 0.000, 6.009)],
}


SAME = {8: 5, 22: 15}  # number: the earlier number with the same start


def names():
    return [f'imazu_{k:02d}' for k in TABLE]


def number(name):
    """7 for imazu_07 or imazu_7, None for other names."""
    m = re.fullmatch(r'imazu_0?(\d{1,2})', str(name))
    return int(m[1]) if m and int(m[1]) in TABLE else None


def encounter(k, model='container_ship', avoid=True, ocean=None):
    """The scenario number k as a dictionary. avoid: as in a scenario file, False: the own ship goes straight on."""
    from .colregs import Avoidance
    from .vehicles import load_vehicle
    vehicle = load_vehicle(model)
    if not vehicle.on_surface or vehicle.kind == 'platform':
        raise ValueError(f'{model} is no ship, the rules of the road are for vehicles that travel on the surface')
    usual = Avoidance(vehicle)
    speed, reach = usual.cruise, 1.2 * usual.horizon * usual.cruise
    others = [{'name': f'ship_{i + 1}', 'model': model,
               'track': {'start': [round(reach * n / RANGE, 1), round(reach * e / RANGE, 1)], 'course': c,
                         'speed': round(speed * float(np.hypot(n, e)) / RANGE, 3)}}
              for i, (c, n, e) in enumerate(TABLE[k])]
    big = vehicle.size[0] > 50.0
    return {'name': f'imazu_{k:02d}', 'description': f'Encounter {k} of Imazu (1987) with {len(others) + 1} vehicles of the type {model}.',
            'duration': round(2.2 * reach / speed), 'dt': 0.2 if big else 0.02, 'ocean': ocean or {'vehicle_effects': False},
            'view': {'focus': 'own'},
            'vehicles': [{'name': 'own', 'model': model, 'start': [-reach, 0, 0], 'initial_speed': speed,
                          'mission': {'type': 'follow', 'points': [[2.0 * reach, 0, 0]], 'speed': speed}, 'avoid': avoid}, *others]}


def _one(job):
    from .scenario import run_scenario
    k, model, avoid = job
    r = run_scenario(encounter(k, model, avoid))
    own = r.vehicles['own']
    every = max(1, len(own['time']) // 300)
    gap = {n: float(np.linalg.norm(d['position'][:, :2] - own['position'][:, :2], axis=1).min()) for n, d in r.vehicles.items() if n != 'own'}
    meetings = [m for m in r.encounters if 'own' in m['vehicles']]
    return {'case': k, 'ships': len(gap), 'distance_min_m': min(gap.values()), 'safe': all(m['safe'] for m in meetings),
            'roles': [m['roles']['own'] for m in meetings], 'broken_rules': sorted({b for m in meetings for b in m['broken_rules']['own']}),
            'extra_way_m': float(np.sum(np.linalg.norm(np.diff(own['position'][:, :2], axis=0), axis=1)) - (own['position'][-1, 0] - own['position'][0, 0])),
            'tracks': {n: np.column_stack([d['time'], d['position'][:, :2]])[::every].round(2).tolist() for n, d in r.vehicles.items()}}


def run_all(model='container_ship', avoid=True, workers=None, cases=None):
    """All encounters in parallel. avoid: True for the method of OceanTwin or 'file.py:Class' for your own."""
    from concurrent.futures import ProcessPoolExecutor
    import os
    if isinstance(avoid, str):
        avoid = {'code': avoid}
    with ProcessPoolExecutor(workers or max(1, (os.cpu_count() or 2) // 2)) as pool:
        yield from pool.map(_one, [(k, model, avoid) for k in cases or TABLE])


def plot_all(results, path):
    """Tracks of all encounters in one picture. The dots on the tracks have the same times."""
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    rows = -(-len(results) // 6)
    figure, axes = plt.subplots(rows, 6, figsize=(12, 2.35 * rows), squeeze=False)
    figure.patch.set_facecolor('#fcfcfb')
    for ax in axes.flat[len(results):]:
        ax.axis('off')
    for ax, r in zip(axes.flat, results):
        reach = -r['tracks']['own'][0][1]
        last = r['tracks']['own'][-1][0]
        for name, track in r['tracks'].items():
            t, n, e = np.array(track).T
            own = name == 'own'
            color = '#2a78d6' if own else '#85837d'
            ax.plot(e / reach, n / reach, color=color, lw=3.0 if own else 2.2, zorder=3 if own else 2, solid_capstyle='round')
            at = np.linspace(0.0, last, 9)[1:-1]
            ax.scatter(np.interp(at, t, e) / reach, np.interp(at, t, n) / reach, s=26 if own else 18, color=color, zorder=4, linewidths=0)
            ax.scatter(e[0] / reach, n[0] / reach, s=60, facecolor='#fcfcfb', edgecolor=color, linewidths=2.2, zorder=5)
        ax.set(xlim=(-1.15, 1.15), ylim=(-1.15, 1.15), xticks=[], yticks=[], aspect='equal')
        for side in ax.spines.values():
            side.set_color('#e4e3df')
        ax.set_title(f"{r['case']}: {r['distance_min_m']:.0f} m", fontsize=17, color='#0b0b0b' if r['safe'] else '#d03b3b', pad=3)
    figure.tight_layout(pad=0.6)
    figure.savefig(path, dpi=170, facecolor=figure.get_facecolor())
    plt.close(figure)
