"""Figures and numbers of the chapter on wind. Run: python make_wind.py"""
from style import *
from oceantwin_core.ocean import Wind, gust_spectrum
from oceantwin_core.shelter import Blocks
from oceantwin_core.vehicles import WIND_SHAPES, load_vehicle

# ---- profile
f, ax = fig(62, 2, gridspec_kw={'width_ratios': [1, 1]})
z = np.geomspace(0.05, 40, 300)
for u, c in zip((5, 10, 20), SERIES):
    w = Wind(u, 180.0)
    ax[0].plot(u * w.factor(z), z, color=c)
    label(ax[0], u * float(w.factor(40.0)) + 0.4, 38 if u < 20 else 38, f'{u} m/s', va='top')
ax[0].axhline(10, color=SOFT, lw=1, ls=(0, (6, 4)))
label(ax[0], 0.3, 11.6, '10 m')
ax[0].set(xlabel='mean wind (m/s)', ylabel='height above the water (m)', xlim=(0, 27), ylim=(0, 40), title='Three winds')
w = Wind(10.0, 180.0)
ax[1].plot(w.factor(z), z, color=BLUE)
ax[1].set_yscale('log')
for name, h in (('Otter', load_vehicle('otter').windage['height']), ('survey boat', load_vehicle('survey_boat').windage['height']), ('supply vessel', load_vehicle('supply_vessel').windage['height']),
                ('container ship', load_vehicle('container_ship').windage['height'])):
    ax[1].plot(w.factor(h), h, 'o', ms=5, color=ORANGE, mec='white', mew=0.8)
    right = h > 5
    label(ax[1], float(w.factor(h)) + (-0.025 if right else 0.03), h * (1.0 if not right else 0.86 if h < 9 else 1.18), name, ha='right' if right else 'left')
    print(f'profile factor at {h} m ({name}): {float(w.factor(h)):.3f}')
ax[1].set(xlabel='wind as part of the wind at 10 m', ylabel='height above the water (m)', xlim=(0.4, 1.15), title='A wind of 10 m/s and four vehicles')
ax[1].set_yticks([0.1, 1, 10], ['0.1', '1', '10'])
save(f, 'wind_profile')
print('slope 10 m/s', 0.0573 * np.sqrt(1 + 1.5), 'factor 1 m', Wind(10., 0.).factor(1.0), 'roughness', Wind(10., 0.).roughness)
for u in (5, 10, 20):
    print(u, 'factor 2 m', Wind(float(u), 0.).factor(2.0), 'factor 0.2', Wind(float(u), 0.).factor(0.2))

# ---- gusts: spectrum and series
f, ax = fig(58, 2, gridspec_kw={'width_ratios': [1, 1.35]})
q = np.geomspace(1 / 3600, 1, 400)
for u, c in zip((5, 10, 20), SERIES):
    ax[0].loglog(q, gust_spectrum(q, float(u)), color=c)
    label(ax[0], 3.1e-4, gust_spectrum(3e-4, float(u)) * 1.02, f'{u} m/s', va='bottom')
ax[0].axvspan(*Wind.band, color=BLUE, alpha=0.07, lw=0)
label(ax[0], 0.028, 0.0045, 'band of\nthe program', ha='center', color=SOFT)
ax[0].set(xlabel='frequency (Hz)', ylabel='spectrum (m²/s² per Hz)', title='Spectrum of the gusts', ylim=(1e-3, 3e4))
w = Wind(10.0, 270.0, gust='natural', seed=4)
t = np.arange(0, 300, 0.5)
a, b = [], []
for x in t:
    w.time = x
    a.append(w.at(0.0, 0.0)[1])
    b.append(w.at(0.0, 200.0)[1])
a, b = np.array(a), np.array(b)
ax[1].plot(t, a, color=BLUE, label='at one place', lw=1.2)
ax[1].plot(t, b, color=ORANGE, label='200 m downwind', lw=1.2)
ax[1].axhline(10, color=SOFT, lw=1, ls=(0, (6, 4)))
ax[1].set(xlabel='time (s)', ylabel='wind along the mean direction (m/s)', title='A mean wind of 10 m/s with gusts', xlim=(0, 300), ylim=(5.5, 14.5))
ax[1].legend(loc='upper right', ncols=2, borderaxespad=0.1)
save(f, 'wind_gusts')
print('lag of 200 m', np.abs(a[:-40] - b[40:]).max())
for u in (5., 10., 20.):
    w = Wind(u, 0.0, gust='natural', seed=1)
    s = np.sqrt(0.5 * np.sum(w.a[0] ** 2))
    print(u, 'std of gusts', s, 'intensity', s / u, 'ISO', 0.06 * (1 + 0.043 * u))
w = Wind(12.0, 0.0, gust='natural', seed=1)
print('gust size 12 m/s', np.sqrt(0.5 * np.sum(w.a[0] ** 2)))

# ---- wind behind a building
f, ax = fig(66, 2, gridspec_kw={'width_ratios': [1.7, 1]})
w = Wind(10.0, 180.0)   # blows to the north
b = Blocks([[0.0, 0.0, 0.0, 12.0, 30.0, 10.0]], w)
n, e = np.meshgrid(np.linspace(-15, 160, 440), np.linspace(-45, 45, 240), indexing='ij')
v = b.part(n, e, 2.0)
v = np.where((n < 6.0) & (np.abs(e) < 15.0), np.nan, v)
im = ax[0].pcolormesh(n, e, v, cmap=SEQ.reversed(), vmin=-0.4, vmax=1, shading='auto', rasterized=True)
ax[0].add_patch(plt.Rectangle((-6, -15), 12, 30, color='#3b434a', lw=0))
far = np.where(n < 7.5, 1.0, v)
c = ax[0].contour(n, e, far, levels=[0.0, 0.5, 0.8, 0.9], colors=[INK], linewidths=0.6)
ax[0].clabel(c, fmt=lambda x: f'{x:.1f}' if x else '0', fontsize=7, manual=[(39, 0), (68, 0), (128, 0), (150, -27)])
ax[0].annotate('', xy=(8, 37), xytext=(-12, 37), arrowprops={'arrowstyle': '-|>', 'color': INK, 'lw': 1})
label(ax[0], 11, 37, 'wind')
ax[0].set(xlabel='distance along the wind (m)', ylabel='distance across the wind (m)', aspect='equal', title='Wind at 2 m, as part of the free wind')
ax[0].grid(False)
f.colorbar(im, ax=ax[0], orientation='horizontal', shrink=0.7, aspect=34, pad=0.03, ticks=[-0.4, 0, 0.5, 1])
x = np.linspace(6.01, 200, 700)
ax[1].plot(x - 6, b.part(x, np.zeros_like(x), 2.0), color=BLUE)
ax[1].axhline(0, color=AXIS, lw=0.8)
ax[1].axhline(1, color=SOFT, lw=1, ls=(0, (6, 4)))
label(ax[1], 150, 1.05, 'free wind', ha='right')
Lr = float(b.Lr[0])
ax[1].plot([Lr], [0], 'o', color=ORANGE, ms=5, mec='white')
ax[1].set(xlabel='distance behind the building (m)', title='On the middle line', xlim=(0, 150), ylim=(-0.4, 1.15))
save(f, 'wind_building')
print('Lr', Lr, 'at 2 m', [(d, round(float(b.part(6.0 + d, 0.0, 2.0)), 2)) for d in (5, 10, 20, 30, 50, 100, 200)])

# ---- wind load
f, ax = fig(60, 2)
g = np.radians(np.linspace(-180, 180, 721))
v = load_vehicle('supply_vessel')
from oceantwin_core.ocean import Ocean
load = np.array([v._wind_on(np.array([-10 * np.cos(x), -10 * np.sin(x)]), 0.0, np.zeros(6), np.eye(3)) for x in g])
load2 = load / 1e3
half = g >= 0
ax[0].plot(np.degrees(g[half]), load2[half, 0], color=BLUE, label='along the ship')
ax[0].plot(np.degrees(g[half]), load2[half, 1], color=ORANGE, label='across the ship')
ax[0].axhline(0, color=AXIS, lw=0.8)
label(ax[0], 100, -4.5, 'along the ship')
label(ax[0], 62, -45.5, 'across the ship')
ax[0].set(xlabel='wind from, against the bow (deg)', ylabel='force (kN)', xticks=[0, 45, 90, 135, 180], xlim=(0, 180), title='Force on the supply vessel')
ax[1].plot(np.degrees(g[half]), load2[half, 5], color=BLUE)
ax[1].axhline(0, color=AXIS, lw=0.8)
ax[1].set(xlabel='wind from, against the bow (deg)', ylabel='turning moment (kN m)', xticks=[0, 45, 90, 135, 180], xlim=(0, 180), title='Turning moment')
save(f, 'wind_load')
i = np.argmin(abs(np.degrees(g) - 90))
print('beam wind 10 m/s supply', load[i])
o = load_vehicle('otter')
print('otter 10 m/s ahead', o._wind_on(np.array([-10., 0.]), 0.0, np.zeros(6), np.eye(3)))
# worked example for the text: supply vessel with the wind of 12 m/s at 10 m from the beam
w = Wind(12.0, 90.0)
wh = 12.0 * float(w.factor(v.windage['height']))
print('wind at', v.windage['height'], 'm:', wh, v._wind_on(np.array([0.0, -wh]), 0.0, np.zeros(6), np.eye(3)), v.windage)
