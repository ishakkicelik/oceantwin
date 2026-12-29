"""Figures and numbers of the chapter on waves. Run: python make_waves.py"""
from style import *
from oceantwin_core.ocean import GRAVITY, SPECTRA, Current, SeaState, WaveField, jonswap, torsethaugen, wave_number, wind_sea

# ---- spectra
w = np.linspace(0.3, 2.6, 800)
f, ax = fig(58, 2)
for name, c, text in (('jonswap', BLUE, 'JONSWAP'), ('pierson_moskowitz', ORANGE, 'Pierson-Moskowitz')):
    ax[0].plot(w, SPECTRA[name](w, 2.0, 8.0), color=c, label=text)
ax[0].set(xlabel='frequency (rad/s)', ylabel='spectrum (m² s)', title='Height 2 m, period 8 s', xlim=(0.3, 2.6), ylim=(0, None))
ax[0].legend(loc='upper right')
for tp, c in ((7.0, BLUE), (12.0, ORANGE)):
    ax[1].plot(w, torsethaugen(w, 2.0, tp), color=c, label=f'peak period {tp:g} s')
ax[1].set(xlabel='frequency (rad/s)', title='Torsethaugen, height 2 m', xlim=(0.3, 2.6), ylim=(0, None))
ax[1].legend(loc='upper right')
save(f, 'wave_spectra')
print('peaks', max(jonswap(w, 2., 8.)), max(SPECTRA['pierson_moskowitz'](w, 2., 8.)), 'Tf 2 m', 6.6 * 2 ** (1 / 3))

# ---- growth
f, ax = fig(56, 2)
x = np.geomspace(500, 1.5e6, 400)
for u, c in zip((5., 10., 20.), SERIES):
    s = np.array([wind_sea(u, q) for q in x])
    for i in (0, 1):
        ax[i].plot(x / 1e3, s[:, i], color=c)
        label(ax[i], 1700, s[-1, i], f'{u:g} m/s')
for i in (0, 1):
    ax[i].set(xscale='log', xlabel='fetch (km)', xlim=(0.5, 1500), ylim=(0, None))
    ax[i].set_xticks([1, 10, 100, 1000], ['1', '10', '100', '1000'])
ax[0].set(title='Significant height (m)')
ax[1].set(title='Peak period (s)')
save(f, 'wave_growth')
for args in ((10., 5e3), (10., 20e3), (10., 100e3), (10., 1e7), (10., 100e3, 3 * 3600.), (15., 100e3, None, 4.0), (15., 100e3)):
    print('wind_sea', args, 'Hs %.2f Tp %.2f' % wind_sea(*args))

# ---- wave number and orbital velocity
f, ax = fig(60, 2)
h = np.geomspace(0.5, 200, 200)
for T, c in zip((4., 8., 12.), SERIES):
    L = np.array([2 * np.pi / wave_number(np.array([2 * np.pi / T]), d)[0] for d in h])
    ax[0].plot(h, L, color=c)
    label(ax[0], 215, L[-1], f'{T:g} s')
    print('length', T, 'deep', 2 * np.pi / wave_number(2 * np.pi / T), '10 m', 2 * np.pi / wave_number(np.array([2 * np.pi / T]), 10.)[0])
ax[0].set(xscale='log', xlabel='water depth (m)', ylabel='wave length (m)', xlim=(0.5, 200), ylim=(0, None), title='Wave length and depth')
ax[0].set_xticks([1, 10, 100], ['1', '10', '100'])
z = np.linspace(0, 10, 200)
om, a = 2 * np.pi / 8, 1.0
k = wave_number(np.array([om]), 10.)[0]
fh = a * om * np.cosh(k * (10 - z)) / np.sinh(k * 10)
fv = a * om * np.sinh(k * (10 - z)) / np.sinh(k * 10)
kd = om ** 2 / GRAVITY
ax[1].plot(fh, z, color=BLUE, label='horizontal, depth 10 m')
ax[1].plot(fv, z, color=ORANGE, label='vertical, depth 10 m')
ax[1].plot(a * om * np.exp(-kd * z), z, color=AQUA, label='both, deep water')
ax[1].invert_yaxis()
ax[1].set(xlabel='largest velocity (m/s)', ylabel='depth below the surface (m)', xlim=(0, 1.15), title='Wave of 1 m and 8 s')
for x, y, text, ha in ((0.90, 3.4, 'horizontal,\n10 m deep', 'left'), (0.27, 5.2, 'vertical,\n10 m deep', 'right'), (0.53, 8.6, 'deep\nwater', 'left')):
    label(ax[1], x + (0.05 if x == 0.9 else 0), y, text, ha=ha)
save(f, 'wave_depth')
print('surface u', fh[0], 'bottom', fh[-1], 'deep at 0', a * om, 'deep at 10', a * om * np.exp(-kd * 10))
# the code gives the same
F = WaveField([], 10.0)
F.a, F.omega, F.k = np.array([1.0]), np.array([om]), np.array([k])
F.beta = F.phase = np.zeros(1); F.cn, F.ce, F.omega_e = np.ones(1), np.zeros(1), np.array([om])
print('check flow', F.flow([0, 0, 3.0], 0.0)[0], np.interp(3.0, z, fh))

# ---- the components of one sea, and its surface
s = SeaState(2.0, 8.0, 270.0)
W = WaveField([s], seed=5)
f, ax = fig(60, 2, gridspec_kw={'width_ratios': [1, 1.3]})
t = np.degrees(W.beta)
ax[0].scatter(W.omega, (np.degrees(W.beta) - 90 + 180) % 360 - 180, s=(W.a / W.a.max()) ** 2 * 46 + 2, color=BLUE, ec='white', lw=0.4)
ax[0].set(xlabel='frequency (rad/s)', ylabel='direction from the mean (deg)', title='The 60 waves of one sea', ylim=(-95, 95), xlim=(0.3, 3.3))
ax[0].set_yticks([-90, -45, 0, 45, 90])
T = np.arange(0, 120, 0.2)
ax[1].plot(T, [W.elevation(0., 0., q) for q in T], color=BLUE, lw=1.2)
ax[1].axhline(0, color=AXIS, lw=0.6)
ax[1].set(xlabel='time (s)', ylabel='surface (m)', title='Surface at one place', xlim=(0, 120))
save(f, 'wave_components')
z = sum(a * np.cos(p - o * np.arange(0, 10800, .5)) for a, o, p in zip(W.a, W.omega, W.phase))
print('4 std', 4 * z.std(), 'max', z.max(), 'components', len(W.a), 'min max w', W.omega.min(), W.omega.max())

# ---- the current shifts the frequency
for flow in (1.0, -1.0):
    k = wave_number(2 * np.pi / 4.0)
    print('wave of 4 s, current', flow, 'encounter period', 2 * np.pi / (2 * np.pi / 4 + k * flow))
print('steepness limit: Hs 2 m needs Tp', np.sqrt(2 * np.pi * 2 / (GRAVITY * 0.075)))
mu = np.linspace(-np.pi / 2, np.pi / 2, 2001)
for q in (2, 8):
    c = np.cos(mu) ** q; print('spread s', q, np.degrees(np.sqrt(2 * (1 - np.sum(np.cos(mu) ** (q + 1)) / np.sum(c)))))
