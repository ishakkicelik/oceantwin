"""Figures and numbers of the chapter on the coast. Run: python make_coast.py"""
from types import SimpleNamespace

from style import *
from oceantwin_core.coastal import SATURATED, WaveMap, edge
from oceantwin_core.ocean import Ocean, SeaState, WaveField, wave_number
from oceantwin_core.reflection import BEACH, QUAY, STONES, Reflections, Wall, coefficient
from oceantwin_core.refraction import Refraction
from oceantwin_core.world import Terrain, World

# ---- a breakwater, long and short crests
n, e = np.arange(-400, 401, 4.0), np.arange(-400, 401, 4.0)
h = np.full((n.size, e.size), -15.0)
h[np.abs(n) < 3.0, :101] = 3.0
f, ax = fig(66, 3, gridspec_kw={'width_ratios': [1, 1, 0.9]})
for q, (a, s, title) in enumerate(((ax[0], 0, 'All waves from the north'), (ax[1], 2, 'Spread sea from the north'))):
    states = [SeaState(1.0, 6.0, 0.0, spreading=s)]
    m = WaveMap(WaveField(states, 15.0), World(15.0, Terrain((n[0], e[0]), 4.0, h)), states, most=210)
    N, E = np.meshgrid(np.linspace(-330, 100, 260), np.linspace(-250, 250, 300), indexing='ij')
    v = m(N, E)
    im = a.pcolormesh(E, N, v, cmap=SEQ, vmin=0, vmax=1.1, shading='auto', rasterized=True)
    from scipy.ndimage import gaussian_filter
    a.set_xticks([-200, 0, 200]); c = a.contour(E, N, np.where((N > -14) & (E < 8), np.nan, gaussian_filter(v, 5)), levels=[0.2, 0.5, 0.8], colors=[INK], linewidths=0.6)
    a.clabel(c, fmt='%.1f', fontsize=7)
    a.fill_between([-250, 0], -6, 6, color='#3a3f44', lw=0)
    a.set(title=title, xlabel='east (m)', aspect='equal')
    a.annotate('', xy=(190, 45), xytext=(190, 92), arrowprops={'arrowstyle': '-|>', 'color': 'white' if False else INK, 'lw': 1})
    a.grid(False)
    print('spreading', s, 'height at 100 m behind, 100 m inside', float(m(-100., -100.)), 'on the line of the shadow', float(m(-100., 0.)), '100 m outside', float(m(-100., 100.)))
ax[0].set(ylabel='north (m)')
s = np.linspace(-4, 5, 600)
ax[2].plot(s, edge(s), color=BLUE)
ax[2].plot(0, 0.5, 'o', color=ORANGE, ms=5, mec='white')
ax[2].axvline(0, color=AXIS, lw=0.6)
label(ax[2], -3.8, 1.1, 'shadow'); label(ax[2], 0.4, 0.12, 'open side')
ax[2].set(title='Height at an edge', ylim=(0, 1.25), xlim=(-4, 5))
ax[2].set_xlabel('σ')
f.colorbar(im, ax=ax[:2], location='bottom', fraction=0.05, aspect=40, label='wave height as part of the open sea')
save(f, 'coast_breakwater')

# ---- a beach
n, e = np.arange(-400, 401, 4.0), np.arange(-400, 401, 4.0)
h = np.broadcast_to(np.minimum(-20.0 + 0.05 * (e + 400.0), 5.0)[None, :], (n.size, e.size)).copy()
f, ax = fig(60, 2)
for hs, c in ((0.5, BLUE), (1.0, ORANGE), (2.0, AQUA)):
    states = [SeaState(hs, 9.0, 270.0, spreading=0)]
    field = WaveField(states, 20.0)
    w = World(20.0, Terrain((n[0], e[0]), 4.0, h))
    m = WaveMap(field, w, states, most=210)
    d = np.linspace(0.4, 19.5, 300)
    at = (20.0 - d) / 0.05 - 400.0
    y = hs * m(0.0 * at, at)
    ax[0].plot(d, y, color=c)
    label(ax[0], 19.3, y[-1] + 0.1, f'{hs:g} m', ha='left')
    print('beach', hs, 'largest', y.max(), 'at depth', d[np.argmax(y)], 'at 2 m', np.interp(2.0, d, y))
d = np.linspace(0, 4.5, 10)
ax[0].plot(d, SATURATED * d, color=SOFT, lw=1, ls=(0, (6, 4)))
label(ax[0], 5.2, 2.55, 'limit of the surf zone', ha='right')
ax[0].set(xlabel='water depth (m)', title='Significant height on a beach (m)', ylim=(0, 2.7), xlim=(0, 19.5))
ax[0].invert_xaxis()


def plane(periods, directions):
    omega, beta = 2.0 * np.pi / np.asarray(periods, float), np.asarray(directions, float)
    return SimpleNamespace(omega=omega, k=omega ** 2 / 9.81, beta=beta, cn=np.cos(beta), ce=np.sin(beta), a=np.ones(omega.size))


MANUAL = {100: (0.0, 0.94, 14.3, 0.94, 42.4, 0.92), 50: (0.0, 0.91, 12.0, 0.91, 34.5, 0.85), 20: (0.0, 1.00, 8.4, 0.99, 23.4, 0.88),
          10: (0.0, 1.14, 6.1, 1.12, 16.8, 0.98), 4: (0.0, 1.39, 3.9, 1.37, 10.8, 1.18)}
waves = plane([15.0] * 3, 0.5 * np.pi - np.radians([0.0, 15.0, 45.0]))
N, E = np.meshgrid(6.0 * np.arange(120), 6.0 * np.arange(160), indexing='ij')
r = Refraction(waves, np.minimum(0.12 * E - 110.0, 3.0), (0.0, 0.0), 6.0)
D = np.geomspace(3.0, 105.0, 200)
A = np.array([[np.degrees(np.arctan2(cn, ce)) for _, _, k, cn, ce in [r.at(360.0, (110.0 - x) / 0.12)]][0] for x in D])
for j, (c, t) in enumerate(((None, ''), (BLUE, '15°'), (ORANGE, '45°'))):
    if c:
        ax[1].plot(D, A[:, j], color=c)
        ax[1].plot(list(MANUAL), [row[2 * j] for row in MANUAL.values()], 'o', color=c, ms=5, mec='white')
        label(ax[1], 100, A[-1, j] + 3.3, t + ' in deep water', ha='left')
ax[1].set(xscale='log', xlabel='water depth (m)', title='Angle to the coast (deg), waves of 15 s', ylim=(0, 48), xlim=(3, 110))
ax[1].set_xticks([3, 10, 30, 100], ['3', '10', '30', '100'])
ax[1].invert_xaxis()
save(f, 'coast_beach')

# ---- a headland
north, east = np.arange(-900, 901, 6.0), np.arange(-250, 251, 6.0)
N, E = np.meshgrid(north, east, indexing='ij')
line = 100.0 - 40.0 * np.cos(2.0 * np.pi * N / 600.0)
h = np.clip(-0.05 * (line - E), -14.0, 3.0) + 1e-4 * E  # a seabed that is not exactly flat
states = [SeaState(1.0, 7.0, 270.0, spreading=0, components=20)]
world = World(14.0, Terrain((north[0], east[0]), 6.0, h))
field = WaveField(states, 14.0)
field.local = WaveMap(field, world, states, most=310)
one = 2 * np.pi / 7.0
regular = WaveField([SeaState(1.0, 7.0, 270.0, spreading=0, components=1)], 14.0)
regular.omega[:] = regular.omega_e[:] = one
regular.k[:] = wave_number(np.array([one]), 14.0)
regular.local = WaveMap(regular, world, states, most=310)
f, ax = fig(78, 2)
gn, ge = np.linspace(-280, 280, 420), np.linspace(-240, 160, 320)
G, H = np.meshgrid(gn, ge, indexing='ij')
dry = np.interp(G.ravel(), north, 100 - 40 * np.cos(2 * np.pi * north / 600)).reshape(G.shape) <= H + 6
z = regular.elevation(G, H, 0.0)
z = np.where(dry, np.nan, z)
ax[0].contourf(H, G, z, levels=[0, 9], colors=['#9dc8f7'])
ax[0].set(title='Crests of waves with 7 s')
K = np.sqrt(np.sum((field.a * field.bend.phase(G, H)[1]) ** 2, -1)) / np.sqrt(np.sum(field.a ** 2))
K = np.where(dry, np.nan, K)
im = ax[1].pcolormesh(H, G, K, cmap=DIV, vmin=0.7, vmax=1.3, shading='auto', rasterized=True)
f.colorbar(im, ax=ax[1], fraction=0.05, aspect=30)
ax[1].set(title='Coefficient of refraction')
for a in ax:
    c = a.contour(E, N, h, levels=[-12, -9, -6, -3], colors=[SOFT], linewidths=0.6)
    [label(a, -178 + 60 * i, -8, f'{12 - 3 * i} m', fontsize=7, ha='left') for i in range(3)]
    a.contourf(E, N, h, levels=[-0.3, 9], colors=['#d9d2c3'])
    a.set(aspect='equal', xlim=(-240, 200), ylim=(-280, 280), xlabel='east (m)')
    a.grid(False)
ax[0].set(ylabel='north (m)')
save(f, 'coast_headland')
i = np.argmin(np.abs(gn)); j = np.nanargmax(np.where(dry[i], np.nan, ge)); print('Kr at headland', K[i, j], 'depth', world.height(gn[i:i+1], ge[j:j+1]))
i = np.argmin(np.abs(gn - 270)); j = np.nanargmax(np.where(dry[i], np.nan, ge)); print('Kr in the bay', K[i, j], 'depth', world.height(gn[i:i+1], ge[j:j+1]))

# ---- walls
f, ax = fig(62, 2, gridspec_kw={'width_ratios': [1, 1.25]})
steep = np.geomspace(0.002, 0.06, 200)  # H / L0
ax[0].plot(steep, np.full(200, QUAY), color=AQUA)
ax[0].plot(steep, coefficient(STONES, 1 / 1.5, steep, 1.0), color=BLUE)
ax[0].plot(steep, coefficient(BEACH, 0.12, steep, 1.0), color=ORANGE)
label(ax[0], 0.0021, 0.95, 'quay'); label(ax[0], 0.0021, 0.66, 'stones, slope 1 to 1.5'); label(ax[0], 0.0036, 0.27, 'beach, slope 0.12')
ax[0].set(xscale='log', xlabel='wave steepness H / L₀', title='Reflection coefficient', ylim=(0, 1), xlim=(0.002, 0.06))
ax[0].set_xticks([0.002, 0.005, 0.02, 0.05], ['0.002', '0.005', '0.02', '0.05'])
ocean = Ocean.from_config({'seabed_depth': 40, 'waves': {'hs': 1.0, 'tp': 4.0, 'direction_from': 200, 'components': 1, 'spreading': 0}}, 1)
ocean.waves.a[:] = 0.5
ocean.waves.omega[:] = ocean.waves.omega_e[:] = np.pi / 2
ocean.waves.k[:] = wave_number(np.array([np.pi / 2]), 40.0)
wall = Wall([0, -60], [0, 60], -1.0, QUAY)
if wall.n[0] > 0:
    wall = Wall([0, -60], [0, 60], 1.0, QUAY)
mirror = Reflections([wall], ocean.waves)
n, e = np.linspace(-120, 0, 160), np.linspace(-120, 120, 240)
T = np.linspace(0, 2 * np.pi / ocean.waves.omega_e[0], 9)[:-1]
v = np.zeros((n.size, e.size))
for i, y in enumerate(n):
    for j, x in enumerate(e):
        A = 0.5 * np.exp(1j * ocean.waves._angle(y, x, 0.0)[0])
        for rows in mirror.of_the_sea(y - 1e-6, x, 0.0):
            A = A + np.sum(rows[:, 0] * np.exp(1j * rows[:, 4]))
        v[i, j] = 2 * abs(A)
im = ax[1].pcolormesh(e, n, v, cmap=SEQ, vmin=0, vmax=2, shading='auto', rasterized=True)
ax[1].fill_between([-60, 60], 0, 5, color='#3a3f44', lw=0)
ax[1].set(title='Wave height (m) in front of a quay', xlabel='east (m)', ylabel='north (m)', aspect='equal', ylim=(-120, 6))
ax[1].grid(False)
f.colorbar(im, ax=ax[1], location='bottom', fraction=0.06, aspect=40)
save(f, 'coast_walls')
print('stones 1 m 6 s', coefficient(STONES, 1 / 1.5, 1.0, 56.2), 'beach', coefficient(BEACH, 0.12, 1.0, 56.2), 'max', v.max(), 'min', v[100:, 80:160].min())
