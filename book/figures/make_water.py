"""Figures and numbers of the chapters on breaking waves, current, tide and water. Run: python make_water.py"""
import csv
from datetime import datetime, timedelta

from style import *
from oceantwin_core.breaking import DEFAULTS, Breaking, absorption, acoustic_range, immersion_factor, whitecap_coverage, wind_noise
from oceantwin_core.ocean import Current, SeaState, WaveField, Wind, wind_sea, wave_number
from oceantwin_core.places import places
from oceantwin_core.tide import Tide, astronomy, node_factors, speed

# ---- foam
f, ax = fig(62, 2, gridspec_kw={'width_ratios': [1, 1.25]})
u = np.linspace(0, 20, 200)
ax[0].plot(u, [100 * whitecap_coverage(x) for x in u], color=BLUE)
ax[0].set(title='White part of the sea (%)', xlabel='wind at 10 m (m/s)', xlim=(0, 20), ylim=(0, 11))
hs, tp = wind_sea(12.0, 100e3)
w = WaveField([SeaState(hs, tp, 270.0)], None, seed=3)
b = Breaking(w, 12.0, None, 3)
n, e = np.linspace(0, 120, 200), np.linspace(0, 160, 266)
N, E = np.meshgrid(n, e, indexing='ij')
s, _, H = b.at(N.ravel(), E.ravel(), 21.0)
s = s.reshape(N.shape)
ax[1].contourf(E, N, w.elevation(N, E, 21.0), levels=[-9, 0, 0.5, 9], colors=['#ffffff', '#e3effd', '#b6d6fa'])
ax[1].contourf(E, N, s, levels=[0.05, 1.01], colors=[MAGENTA])
ax[1].set(title='Crests that break now', xlabel='east (m)', ylabel='north (m)', aspect='equal')
ax[1].grid(False)
save(f, 'break_foam')
print('W 5, 10, 15, 20:', [round(100 * whitecap_coverage(x), 2) for x in (5., 10., 15., 20.)], 'sea', hs, tp, 'limit', b.limit, 'part now', np.mean(s > 0.05), 'largest H', H[s.ravel() > 0.5].max() if (s > 0.5).any() else None)
i = np.argmax(s.ravel()); st, c, h = b.at(N.ravel()[i], E.ravel()[i], 21.0)
print('one crest: strength', st, 'speed', np.hypot(*c[0]), 'height', h, 'roller area', 0.9 * h ** 2)
w2, wk = np.pi / 2, wave_number(np.pi / 2)  # a breaker of 1 m with a crest speed of 6 m/s against the side of the Otter
from oceantwin_core.vehicles import load_vehicle
o = load_vehicle('otter'); print('Otter size', o.size, 'mass', o.mass)
thick = min(0.9 * 1.0 / 4.0, o.size[2]); print('push of a 1 m breaker with 6 m/s on the side of the Otter: thickness', thick, 'force', 0.5 * 1025 * 1.0 * thick * o.size[0] * 36)

# ---- propeller and sound
f, ax = fig(56, 2)
x = np.linspace(-1, 2.2, 400)
ax[0].plot(x, immersion_factor(x), color=BLUE)
ax[0].set(title='Thrust near the surface', xlabel='shaft depth / propeller radius', ylabel='part of the thrust in deep water', ylim=(0, 1.08), xlim=(-1, 2.2))
u = np.linspace(0, 20, 60)
for r, c in ((500.0, BLUE), (1000.0, ORANGE), (2000.0, AQUA)):
    y = [acoustic_range(r, x) for x in u]
    ax[1].plot(u, np.array(y) / 1000, color=c)
    label(ax[1], 5.3, acoustic_range(r, 5.0) / 1000 + 0.13, f'{r:.0f} m')
ax[1].set(title='Range of an acoustic link (km)', xlabel='wind (m/s)', xlim=(0, 20), ylim=(0, None))
save(f, 'break_thrust')
print('immersion 0, 0.5, 1:', immersion_factor([0, .5, 1.0]), 'absorption 25 kHz', absorption(25.0), 'range 1000 m at 10, 15 m/s', acoustic_range(1000., 10.), acoustic_range(1000., 15.), 'noise 5, 10', wind_noise(5.), wind_noise(10.))

# ---- current
f, ax = fig(60, 2)
z = np.linspace(0, 30, 200)
for c, col, text, y in ((Current(0.5, 0., profile='power', depth=30.), BLUE, 'power law', 24), (Current(0.5, 0., depth=30.), ORANGE, 'uniform', 15)):
    ax[0].plot([c.velocity(q)[0] for q in z], z, color=col)
d = Current(0.0, 0., depth=30.); d.driven_by(Wind(10.0, 180.0))
ax[0].plot([d.velocity(q)[0] for q in z], z, color=AQUA)
label(ax[0], 0.39, 22, 'power law', ha='right'); label(ax[0], 0.515, 8, 'uniform'); label(ax[0], 0.165, 9, 'driven by a wind\nof 10 m/s')
ax[0].invert_yaxis()
ax[0].set(title='Three profiles in 30 m of water', xlabel='current (m/s)', ylabel='depth (m)', xlim=(0, 0.62))
T = np.geomspace(1.5, 20, 100)
k = wave_number(2 * np.pi / T, 30.0)
for c, col in ((Current(0.5, 0., profile='power', depth=30.), BLUE), (Current(0.5, 0., depth=30.), ORANGE), (d, AQUA)):
    ax[1].plot(T, c.under_waves(k)[:, 0], color=col)
label(ax[1], 9, 0.512, 'uniform', va='bottom'); label(ax[1], 9, 0.425, 'power law'); label(ax[1], 9, 0.155, 'driven by the wind')
ax[1].set(title='The current that waves feel', xlabel='wave period (s)', ylabel='current (m/s)', ylim=(0, 0.6), xlim=(0, 20))
save(f, 'current_profile')
p = Current(0.5, 0., profile='power', depth=30.)
print('power at 0, 15, 27 m', [round(p.velocity(q)[0], 3) for q in (0., 15., 27.)], 'driven at 0, 15', d.velocity(0.)[0], d.velocity(15.)[0])
print('waves feel: 3 s, 8 s, 15 s', p.under_waves(wave_number(2 * np.pi / np.array([3., 8., 15.]), 30.))[:, 0], d.under_waves(wave_number(2 * np.pi / np.array([3., 8., 15.]), 30.))[:, 0])

# ---- tide against NOAA
with open(CORE / 'test' / 'data' / 'noaa_tides.csv', encoding='utf-8') as g:
    rows = list(csv.DictReader(line for line in g if not line.startswith('#')))
noaa = {k: np.array([float(r[k]) for r in rows]) for k in rows[0]}
hours = np.arange(48)
fine = np.linspace(0, 47, 600)
f, ax = fig(98, 2, 2, sharex=True)
names = {'golden_gate': 'Golden Gate', 'maui': 'Maui'}
for j, (key, name) in enumerate(names.items()):
    q = places()[key]
    a = Tide(q['tide']['constants'], '2026-07-01 00:00')
    ax[0, j].plot(fine, a(3600 * fine), color=BLUE, label='OceanTwin')
    ax[0, j].plot(hours[::2], noaa[key + '_tide'][::2], 'o', color=ORANGE, ms=3.6, mec='white', mew=0.5, label='NOAA prediction')
    c = Tide(q['tidal_current']['constants'], '2026-07-01 00:00', q['tidal_current']['mean'])
    ax[1, j].plot(fine, c(3600 * fine), color=BLUE)
    ax[1, j].plot(hours[::2], noaa[key + '_current'][::2] / 100, 'o', color=ORANGE, ms=3.6, mec='white', mew=0.5)
    ax[0, j].set(title=f'{name}: tide (m)', xlim=(0, 48)); ax[1, j].set(title=f'{name}: current (m/s)', xlabel='hours after 1 July 2026, 00:00 UTC')
    ax[1, j].set_xticks(range(0, 49, 12))
    print(name, 'tide max diff', np.abs(a(3600 * hours) - noaa[key + '_tide']).max(), 'current', np.abs(100 * c(3600 * hours) - noaa[key + '_current']).max(), 'cm/s; range', np.ptp(a(3600 * fine)), 'current max', c(3600 * fine).max(), c(3600 * fine).min())
m = Tide(places()['monterey_canyon']['tide']['constants'], '2026-07-01 00:00'); print('Monterey', np.abs(m(3600 * hours) - noaa['monterey_canyon_tide']).max())
ax[0, 0].set_ylim(-1.7, 1.6); ax[0, 0].legend(loc='lower left', ncols=2, borderaxespad=0.1, handlelength=1.4, columnspacing=1)
save(f, 'tide_noaa')

# ---- factors over 19 years
f, ax = fig(50, 2, gridspec_kw={'width_ratios': [1.2, 1]})
years = np.arange(2020, 2040, 0.1)
F = {n: [] for n in ('M2', 'O1', 'K1')}
for y in years:
    a = astronomy(datetime(int(y), 1, 1) + timedelta(days=365.25 * (y - int(y))))
    g = node_factors(a[3], a[5])
    for n in F:
        F[n].append(g[n][0])
for n, c in zip(F, SERIES):
    ax[0].plot(years, F[n], color=c)
    label(ax[0], 2040.2, F[n][-1] , n)
ax[0].set(title='The factor f of three constituents', xlim=(2020, 2040), ylim=(0.78, 1.22))
ax[0].set_xticks([2020, 2025, 2030, 2035, 2040])
q = places()['golden_gate']['tide']['constants']
big = sorted(q, key=lambda n: -q[n][0])[:8]
ax[1].bar(range(8), [q[n][0] for n in big], color=BLUE, width=0.62)
ax[1].set_xticks(range(8), big)
ax[1].tick_params(axis='x', length=0)
ax[1].grid(axis='x', visible=False)
ax[1].set(title='Amplitudes at San Francisco (m)')
save(f, 'tide_factors')
print('speeds', {n: round(speed(n), 4) for n in ('M2', 'S2', 'K1', 'O1')}, 'hours', {n: round(360 / speed(n), 2) for n in ('M2', 'S2', 'K1', 'O1')}, {n: (len(places()[n]['tide']['constants'])) for n in places()}, q)
print('f range', {n: (min(F[n]), max(F[n])) for n in F})
