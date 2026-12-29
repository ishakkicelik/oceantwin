"""Turning circle and zigzag of the container ship, next to MSS and to the paper of Son and Nomoto."""
import os
import sys
from concurrent.futures import ProcessPoolExecutor
from math import radians
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE), str(HERE.parents[1] / 'oceantwin_core'), str(HERE.parents[1] / 'oceantwin_core' / 'test')]
from style import *  # noqa: E402,F403
import test_maneuvers as t  # noqa: E402
from oceantwin_core import load_vehicle  # noqa: E402


def turn(u, psi, r):
    return -radians(35) * (round(u) >= 100), 80.0


def paper(u, psi, r):
    return radians(15), t.RPM


def curve(own):
    ship = load_vehicle('container_ship', stability='linear', metacentric_height=3.0, **({} if own else t.MSS))
    return [t.steady_turn(ship, radians(a)) for a in ANGLES]


ANGLES = [a for a in range(-35, 36, 5) if a]
JOBS = {'turn': (t.sail, (turn, 700), t.MSS), 'zigzag': (t.sail, (t.Zigzag(20, 10, 10, 80.0), 600), t.MSS),
        **{gm: (t.sail, (paper, 330, t.SPEED, t.RPM), {'metacentric_height': gm}) for gm in (3.0, 0.5, 0.3)},
        'ours': (curve, (True,), {}), 'mss': (curve, (False,), {})}


def work(k):
    f, a, o = JOBS[k]
    return k, np.array(f(*a, **o))


if __name__ == '__main__':
    with ProcessPoolExecutor(4) as pool:
        R = dict(pool.map(work, JOBS))
    f, ax = fig(118, 2, 2)
    (a, b), (c, d) = ax
    want, z = t.D['turn_fine'].T, t.D['zigzag_fine'].T
    a.plot(want[5], want[4], color=ORANGE, lw=3.4, alpha=0.45, label='MSS'); a.plot(R['turn'][2], R['turn'][1], color=BLUE, lw=1.0, label='OceanTwin')
    a.set(title='Turning circle of MSS (m)', xlabel='east (m)', ylabel='north (m)', aspect='equal', xlim=(-1550, 350)); a.legend(loc='center', bbox_to_anchor=(0.42, 0.58))
    b.plot(z[0], z[6], color=ORANGE, lw=3.4, alpha=0.45, label='MSS'); b.plot(R['zigzag'][0], np.degrees(R['zigzag'][4]), color=BLUE, lw=1.0, label='OceanTwin')
    b.set(title='Zigzag of MSS: heading (deg)', xlabel='time (s)', xlim=(0, 600), ylim=(-26, 17)); b.legend(loc='lower center', ncols=2)
    for gm, right, top, color in ((3.0, 1248, 873, BLUE), (0.5, 1110, 808, AQUA), (0.3, 957, 731, ORANGE)):
        q = R[gm]; c.plot(q[2], q[1], color=color, label=f'{gm:g} m')
        i, j = q[2].argmax(), q[1].argmax()
        c.plot([right, q[2][j]], [q[1][i], top], 'o', mfc='white', mec=color, ms=4.5, mew=1.1, zorder=5)
    c.plot([], [], 'o', mfc='white', mec=INK, ms=4.5, mew=1.1, label='paper')
    c.set(title='Turning circle of the paper (m)', xlabel='east (m)', ylabel='north (m)', aspect='equal', xlim=(-80, 2000)); c.legend(title='GM', loc='upper right', title_fontsize=7.8)
    for k, color, name in (('mss', ORANGE, 'MSS'), ('ours', BLUE, 'OceanTwin')):
        for i in (0, 1):
            half = [np.array(ANGLES) < 0, np.array(ANGLES) > 0]
            y = R[k][:, i]
            d.plot(sorted([*ANGLES, 0]), np.insert(y, len(ANGLES) // 2, i), color=color, lw=3.4 if k == 'mss' else 1.0, alpha=0.45 if k == 'mss' else 1.0, label=name if i == 0 else None)
    for m in (t.TURNING, t.SLOWING):
        d.plot(*np.array(m).T, 'o', mfc='white', mec=INK, ms=4, mew=1.0, zorder=5, label='model test' if m is t.TURNING else None)
    d.axhline(0, color=AXIS, lw=0.6); d.set(title='Steady turns: speed $V/V_0$ and rate $r\'$', xlabel='rudder (deg)', xlim=(-37, 37), ylim=(-0.75, 1.1)); d.legend(loc='lower right')
    save(f, 'maneuvers')
    if os.environ.get('LOOK'):
        f.savefig(os.environ['LOOK'], dpi=200)
    n = lambda k, i: R[k][:, i]
    print('V/V0 at 35 deg: ours', n('ours', 1)[-1], 'MSS', n('mss', 1)[-1], "r' rms ours", *[np.sqrt(np.mean([(np.interp(a, sorted([*ANGLES, 0]), np.insert(n(k, 0), len(ANGLES) // 2, 0)) - m) ** 2 for a, m in t.TURNING])) for k in ('ours', 'mss')])
    print('V/V0 rms', *[np.sqrt(np.mean([(np.interp(a, sorted([*ANGLES, 0]), np.insert(n(k, 1), len(ANGLES) // 2, 1)) - m) ** 2 for a, m in t.SLOWING])) for k in ('ours', 'mss')])
