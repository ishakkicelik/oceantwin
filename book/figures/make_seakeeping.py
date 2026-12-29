"""Figures and numbers of the chapter on waves and floating hulls. Run: python make_seakeeping.py"""
import sys
from pathlib import Path

from style import *
from oceantwin_core.drift import WaveDrift, thrown_back
from oceantwin_core.ocean import Ocean, SeaState, WaveField, _over_a_length
from oceantwin_core.simulator import Simulator
from oceantwin_core.vehicles import load_vehicle

sys.dont_write_bytecode = True
sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'oceantwin_core' / 'test'))
import test_ship_motions as T

# ---- heave and pitch in head waves against ShipX
f, ax = fig(58, 2)
name, table, change = T.CONTAINER
v = load_vehicle(name, **change)
ratio = np.linspace(0.45, 4.0, 60)
P = np.sqrt(2 * np.pi * ratio * v.size[0] / 9.81)
mine = np.array([T.motions(v, p, 180, (1, 2, 3, 4)) for p in P])
dots = np.linspace(0.5, 4, 15)
theirs = np.array([T.shipx(table, np.sqrt(2 * np.pi * q * v.size[0] / 9.81), 180) for q in dots])
for a, i, t in ((ax[0], 0, 'Heave / wave amplitude'), (ax[1], 2, 'Pitch / wave slope')):
    a.plot(ratio, np.abs(mine[:, i]), color=BLUE, label='OceanTwin')
    a.plot(dots, np.abs(theirs[:, i]), 'o', color=ORANGE, ms=4, mec='white', mew=0.6, label='ShipX')
    a.set(title=t, xlabel='wave length / ship length', xlim=(0.4, 4), ylim=(0, 1.15)); a.legend(loc='lower right')
save(f, 'sea_heave_pitch')
for q in (1.0, 2.0, 3.0):
    p = np.sqrt(2 * np.pi * q * v.size[0] / 9.81); print('ratio', q, np.abs(T.motions(v, p, 180, (1, 2, 3, 4))[[0, 2]]), np.abs(T.shipx(table, p, 180)[[0, 2]]))

# ---- drift
f, ax = fig(54, 2)
x = np.linspace(0.001, 3, 300)
ax[0].plot(x, thrown_back(2 * x), color=BLUE)
ax[0].set(title='Part of the wave that is thrown back', xlabel='wave number × draft', ylim=(0, 1.05), xlim=(0, 3))
w, d = WaveField([SeaState(2.0, 7.0, 270.0)], seed=1), WaveDrift(83.0, 18.0, 5.0, 'supply')
t = np.arange(0, 300, 0.25)
F = np.array([d.force(w, np.zeros(3), 0.0, 0.0, q)[1] for q in t]) / 1e3
ax[1].plot(t, F, color=BLUE); ax[1].axhline(np.mean(F), color=SOFT, lw=0.8, dashes=(6, 4)); label(ax[1], 298, 780, 'dashed: mean', ha='right')
ax[1].set(title='Force on the supply vessel (kN)', xlabel='time (s)', ylim=(0, None), xlim=(0, 300))
save(f, 'sea_drift')
mean = np.sum(d.mean(w.k, w.beta) * w.a[:, None] ** 2, 0)
print('drift mean', F.mean(), 'theory', mean[1] / 1e3, 'max', F.max())
for n in ('otter', 'survey_boat'):
    v = load_vehicle(n); s = Ocean(waves=WaveField([SeaState(1.0, 4.0, 270.0)], seed=1))
    q = np.mean([v.drift_force(np.zeros(6), np.zeros(3), np.eye(3), s, a)[1] for a in np.arange(0, 600, 0.5)]); print(n, 'beam drift at hs 1 m, tp 4 s:', q, 'N')

# ---- water on deck
o = Ocean.from_config({'waves': {'hs': 6.0, 'tp': 10.0, 'direction_from': 90.0}}, 2)
s = Simulator(load_vehicle('supply_vessel'), o, 0.05)
rec, best = [], (0, None)
for i in range(int(240 / 0.05)):
    s.step(); m = s.deck.mass; rec.append((s.t, m, np.degrees(s.euler[0])))
    if m > best[0]: best = m, s.deck.wells[0].h.copy(), s.t
rec = np.array(rec); W = s.deck.wells[0]
print('most water', best[0] / 1e3, 't at', best[2], 'roll max', np.abs(rec[:, 2]).max(), 'cells', W.shape, W.dx)
f, ax = fig(84, 1, 2, gridspec_kw={'height_ratios': [1, 1.05]})
ax[0].fill_between(rec[:, 0], rec[:, 1] / 1e3, color=BLUE, alpha=0.25, lw=0); ax[0].plot(rec[:, 0], rec[:, 1] / 1e3, color=BLUE)
ax[0].set(title='Water on deck (t)', xlabel='time (s)', xlim=(0, 240), ylim=(0, None))
h = np.ma.masked_less(best[1], 0.002)
im = ax[1].pcolormesh(W.corners[:, :, 0], W.corners[:, :, 1], h, cmap=SEQ, vmin=0, edgecolors='#c9d6e2', linewidth=0.4)
ax[1].set(title=f'Depth on deck after {best[2]:.0f} s (m)', xlabel='from the middle of the ship (m)', ylabel='to starboard (m)', aspect='equal', ylim=(9.05, -9.05)); ax[1].grid(False)
c = f.colorbar(im, ax=ax[1], shrink=0.95, pad=0.02); c.outline.set_visible(False)
save(f, 'sea_deck')
