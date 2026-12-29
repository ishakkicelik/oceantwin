"""Figures of the section on the light under water. Run: python make_light.py"""
from style import *
from PIL import Image
from oceantwin_core.gazebo import CAUSTIC_DEPTHS, CAUSTIC_SIZE, CAUSTIC_TILES, FORWARD, _spectrum, caustics, elfouhaily, optics
from oceantwin_core.ocean import Ocean

SUN = np.radians(55.0)


def loss(V, height=SUN):
    a, b, _ = optics(V)
    mu = 0.4 * 0.856 + 0.6 * np.sqrt(1.0 - np.cos(height) ** 2 / 1.796)
    return np.sqrt(a * a + (0.425 * mu - 0.190) * a * b) / mu


f, ax = fig(58, 2, sharey=True)
d = np.linspace(0, 60, 300)
for A, V, name in ((ax[0], 20, 'visibility 20 m'), (ax[1], 4, 'visibility 4 m')):
    K = loss(V)
    for i, (c, t) in enumerate(((RED, 'red'), (GREEN, 'green'), (BLUE, 'blue'))):
        A.semilogx(100 * np.exp(-K[i] * d), d, color=c, label=t)
    print(V, 'K', K.round(3), 'at 20 m', (100 * np.exp(-K * 20)).round(2), 'depth of 1 %', (np.log(100) / K).round(1))
    A.set(title=f'Daylight, {name}', xlabel='share of the light below the surface (%)', xlim=(0.01, 100), ylim=(60, 0))
    A.set_xticks([0.01, 0.1, 1, 10, 100], ['0.01', '0.1', '1', '10', '100']); A.minorticks_off()
ax[0].set_ylabel('depth (m)')
for x, y, t in ((0.32, 21, 'red'), (0.30, 50, 'green'), (13.5, 51, 'blue')):
    label(ax[0], x, y, t, ha='left')
for x, y, t in ((0.055, 14, 'red'), (0.9, 25, 'green'), (0.14, 24, 'blue')):
    label(ax[1], x, y, t, ha='left')
save(f, 'light_depth')

# ---- the net of light, with the waves of media/scenarios/depth_20m.yaml
sea = Ocean.from_config({'seabed_depth': 21.05, 'visibility': 20, 'waves': {'hs': 0.25, 'tp': 3, 'direction_from': 200}, 'wind': {'speed': 5, 'direction_from': 200}}, 1)
w = sea.waves
toward = np.array([sea.wind.mean[1], sea.wind.mean[0]]) / np.hypot(*sea.wind.mean)
az = np.radians(225.0)
sun = np.array([np.cos(SUN) * np.sin(az), np.cos(SUN) * np.cos(az), np.sin(SUN)])
_, b, _ = optics(20.0)
found, shown = {}, []
for depths, tile in zip(CAUSTIC_DEPTHS, CAUSTIC_TILES):
    m = 2 * CAUSTIC_SIZE
    kx, ky, k, power = _spectrum(tile, m, 5.0, toward, float(w.k.max()), (w.a, w.k, w.ce, w.cn))
    many = np.geomspace(0.8 * np.pi / tile * m, 2000.0, 60)
    rough = float(np.sum(elfouhaily(many, 5.0)[0] * many ** 2 * np.gradient(many)))
    rng = np.random.default_rng(6)
    h = np.sqrt(power) * (rng.normal(size=(m, m)) + 1j * rng.normal(size=(m, m))) * m * m
    slopes = [np.real(np.fft.ifft2(1j * q * h)) for q in (kx, ky)]
    for depth, light in zip(depths, caustics(depths, tile, sun, slopes, float(b[1]), CAUSTIC_SIZE, rough)):
        found[float(depth), tile] = light
        print(f'depth {depth:5.1f} m, side {tile} m: mean {light.mean():.4f}, rms {light.std():.3f}, highest {light.max():.2f}')
f, ax = fig(47, 4)
for A, key in zip(ax, ((0.8, 2.6), (3.2, 12.0), (6.4, 12.0), (12.8, 12.0))):
    im = A.imshow(found[key], cmap='gray', vmin=0.3, vmax=1.9, extent=(0, key[1], 0, key[1]), origin='lower', interpolation='bicubic')
    A.set(title=f'{key[0]:g} m deep', xlabel='m'); A.grid(False)
    A.set_xticks([0, 1, 2] if key[1] < 5 else [0, 4, 8, 12]); A.set_yticks([])
cb = f.colorbar(im, ax=ax, fraction=0.025, aspect=14, pad=0.02, shrink=0.62); cb.set_ticks([0.5, 1.0, 1.5])
save(f, 'light_net')

# ---- lamps and scattering
f, ax = fig(50, 2)
a = np.linspace(-90, 90, 400)
for beam, c in ((135, BLUE), (60, ORANGE)):
    n = np.log(0.5) / np.log(np.cos(np.radians(beam / 2)))
    I = 1500 * (n + 1) / (2 * np.pi)
    print('beam', beam, 'm', n, 'I0', I)
    ax[0].plot(a, I * np.cos(np.radians(a)) ** n, color=c)
    label(ax[0], 21 if beam == 60 else -47, 1180 if beam == 60 else 420, f'beam {beam}°', ha='left' if beam == 60 else 'right')
ax[0].set(title='Strength of a lamp of 1500 lm (cd)', xlabel='angle from the axis (deg)', xlim=(-90, 90), ylim=(0, 1450)); ax[0].set_xticks([-90, -45, 0, 45, 90])
t = np.linspace(0, 180, 800); g = FORWARD
p = (1 - g * g) / (4 * np.pi * (1 + g * g - 2 * g * np.cos(np.radians(t))) ** 1.5)
ax[1].semilogy(t, p, color=BLUE)
ax[1].set(title='Scattered light per unit of solid angle (1/sr)', xlabel='angle of the turn (deg)', xlim=(0, 180)); ax[1].set_xticks([0, 45, 90, 135, 180])
for q in (5, 10, 30):
    x = np.radians(q); c = np.cos(x); F = (1 - g * g) / (2 * g) * (1 / (1 - g) - 1 / np.sqrt(1 + g * g - 2 * g * c)); print('share turned by less than', q, F)
save(f, 'light_lamp')

im = Image.open(HERE.parents[1] / 'media' / 'gazebo_depths.jpg').convert('RGB'); im.save(HERE / 'photo_depths.jpg', quality=90, dpi=(300, 300)); print(im.size)
