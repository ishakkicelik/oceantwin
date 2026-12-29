"""Figure of the chapter on the water and the seabed. Run: python make_seabed.py"""
from style import *
from oceantwin_core.world import Terrain, metres_per_degree

f, ax = fig(52, 2, gridspec_kw={'width_ratios': [1.35, 1]})
east = np.linspace(-250, 90, 600)
for s, c in ((0.05, BLUE), (0.12, ORANGE), (0.35, AQUA)):
    t = Terrain.generate(20.0, {'line': [[-400, 0], [400, 0]], 'land': 'right', 'slope': s, 'height': 12.0, 'roughness': 0.0}, area=[-200, -300, 200, 120], cells=600)
    h = t(0.0 * east, east)
    ax[0].plot(east, h, color=c)
    at = {0.05: -118, 0.12: -105, 0.35: -88}[s]
    label(ax[0], at, float(t(0.0, at)) + (1.6 if s < 0.3 else -1.8), f'slope {s:g}', ha='right' if s < 0.3 else 'left')
    print(s, [round(float(t(0.0, x)), 2) for x in (-10., -50., -100., -200.)])
ax[0].axhline(0, color=SOFT, lw=1, ls=(0, (6, 4)))
label(ax[0], -245, 1.6, 'water level')
ax[0].set(title='A coast from its entry', xlabel='distance to the water line (m)', ylabel='height (m)', xlim=(-250, 90), ylim=(-23, 14))
t = Terrain.generate(12.0, None, [{'at': [0, 0], 'radius': 30, 'height': 6}], area=[-120, -120, 120, 120], seed=3)
g = np.linspace(-110, 110, 240)
N, E = np.meshgrid(g, g, indexing='ij')
h = t(N, E)
im = ax[1].contourf(E, N, h, levels=[-12, -10, -8, -6, -4, -2, 0], cmap=SEQ.reversed(), extend='min')
ax[1].contourf(E, N, h, levels=[0, 20], colors=['#d9d2c3'])
c = ax[1].contour(E, N, h, levels=[-10, -6, -2], colors=[INK], linewidths=0.4)
ax[1].set(title='An island, depth in m', aspect='equal', xlabel='east (m)', ylabel='north (m)')
ax[1].grid(False)
cb = f.colorbar(im, ax=ax[1], fraction=0.05, aspect=22)
cb.set_ticks([-12, -8, -4, 0], labels=['12', '8', '4', '0'])
save(f, 'seabed_coast')
print('one degree at 37.82 N', metres_per_degree(37.82))
