"""Pictures of the cover and of the first pages of the parts. Run: python make_art.py"""
from style import *
from PIL import Image
from oceantwin_core.world import Terrain
from pathlib import Path
import yaml

MAPS = CORE / 'oceantwin_core' / 'maps'
PLACES = yaml.safe_load((MAPS / 'places.yaml').read_text(encoding='utf-8'))
W, H = 170, 240


def plain(width, height):
    f = plt.figure(figsize=(width / 25.4, height / 25.4), layout='none')
    ax = f.add_axes([0, 0, 1, 1])
    ax.axis('off')
    return f, ax


def terrain(name, size, spacing, origin):
    return Terrain.read(MAPS / f'{name}.tif', origin=origin, size=size, spacing=spacing, water_level=PLACES[name]['zero'])


def contours(name, origin, size, step, art, width=W, height=H, deep='#3f7ea6', land='#d9b56a', alpha=0.75, smooth=2, every=5, lowest=None):
    from scipy.ndimage import gaussian_filter
    t = terrain(name, list(size), max(size) / 520, origin)
    h = gaussian_filter(t.height, smooth)
    n = t.origin[0] + np.arange(h.shape[0]) * t.spacing
    e = t.origin[1] + np.arange(h.shape[1]) * t.spacing
    f, ax = plain(width, height)
    low = lowest or h.min()
    levels = np.arange(np.floor(low / step) * step, 0, step)
    big = levels[np.isclose(levels % (every * step), 0)]
    ax.contour(e, n, h, levels=levels, colors=[deep], linewidths=0.45, alpha=alpha, linestyles='solid')
    ax.contour(e, n, h, levels=big, colors=[deep], linewidths=0.95, alpha=alpha, linestyles='solid')
    ax.contour(e, n, h, levels=[0.0], colors=[land], linewidths=1.1)
    ax.contour(e, n, h, levels=np.arange(20, h.max(), 40), colors=[land], linewidths=0.35, alpha=0.5)
    ax.set(xlim=(e[0], e[-1]), ylim=(n[0], n[-1]))
    f.savefig(HERE / f'{art}.svg', transparent=True)
    plt.close(f)
    print('  ', art, h.min(), h.max(), len(levels))


def cover():
    im = Image.open(HERE.parents[1] / 'media' / 'harbor.jpg').convert('RGB')
    w, h = im.size
    wide = int(h * 170 / 128)
    x = 330
    im.crop((x, 0, x + wide, h)).save(HERE / 'cover_photo.jpg', quality=93, dpi=(300, 300))
    contours('monterey_canyon', (36.7965, -121.845), (4600, 4600 * W / 112), 20, 'cover_lines', W, 112, deep='#2f6f98', alpha=0.6)


def sea():
    from oceantwin_core.ocean import Ocean
    o = Ocean.from_config({'waves': {'hs': 2.0, 'tp': 7.0, 'direction_from': 215, 'spreading': 6}}, 5)
    e, n = np.meshgrid(np.linspace(0, 340, 500), np.linspace(0, 480, 700))
    z = o.elevation(n, e, 12.0)
    f, ax = plain(W, H)
    ax.contour(e, n, z, levels=np.arange(0.15, 2.4, 0.15), colors=['#4b8fb8'], linewidths=0.6, alpha=0.8)
    ax.contour(e, n, z, levels=[0.0], colors=['#2c6488'], linewidths=0.4, alpha=0.7)
    ax.set(xlim=(0, 340), ylim=(0, 480))
    f.savefig(HERE / 'part2.svg', transparent=True)
    plt.close(f)


def rays():
    """Rays of a multibeam sonar above the seabed of Lahaina, seen from the side. Heights are drawn three times larger."""
    from oceantwin_core.scenario import build_scenario, load_scenario
    c = load_scenario('maui'); c['vehicles'] = [v for v in c['vehicles'] if v['name'] == 'boat']
    world, agents, _ = build_scenario(c)
    a = agents['boat']; n0, e0 = a.sim.position[:2]
    turn = np.radians(-35.0)

    def flat(n, e, z):  # a drawing with parallel lines of sight
        x, y = (e - e0) * np.cos(turn) - (n - n0) * np.sin(turn), (e - e0) * np.sin(turn) + (n - n0) * np.cos(turn)
        return x, 0.42 * y + 3.0 * z
    f, ax = plain(W, H)
    s = np.arange(-260, 261, 8.0); fine = np.linspace(-260, 260, 260)
    for q in s:
        ax.plot(*flat(n0 + q, e0 + fine, world.height(np.full(fine.size, n0 + q), e0 + fine)), color='#3f7ea6', lw=0.5, alpha=0.75)
        ax.plot(*flat(n0 + fine, e0 + q, world.height(n0 + fine, np.full(fine.size, e0 + q))), color='#3f7ea6', lw=0.3, alpha=0.6)
    s = a.sensors._multibeam(a.sim, a.sensors.settings['multibeam'], {'bias': 0.0, 'noise': 0.0}, a.sensors.rng['multibeam'])
    for k in range(-26, 1, 1):  # the pings before this one, along the track to the north
        at = np.array([n0 + 7.0 * k, e0])
        d = a.sensors.rays['multibeam'] @ a.sim.R.T
        r = world.cast(np.array([*at, 0.2]), d, 150.0)
        p = np.array([*at, 0.2]) + r[:, None] * d
        ax.plot(*flat(p[:, 0], p[:, 1], -p[:, 2]), color='#d9b56a', lw=0.8, alpha=0.9)
    for q in p[::3]:
        x, y = flat(np.array([n0, q[0]]), np.array([e0, q[1]]), np.array([0.0, -q[2]]))
        ax.plot(x, y, color='#e9d3a0', lw=0.55, alpha=0.9)
    x, y = flat(np.array([n0]), np.array([e0]), np.array([0.0]))
    ax.plot(x, y, 'o', color='#ffffff', ms=4)
    ax.set(xlim=(-170, 170), ylim=(-300, 180))
    f.savefig(HERE / 'part4.svg', transparent=True); plt.close(f); print('   part4')


def bend():
    """Waves of 6 s that bend around a round island and a shoal."""
    from oceantwin_core.coastal import WaveMap
    from oceantwin_core.ocean import SeaState, WaveField, wave_number
    from oceantwin_core.world import World
    q = np.arange(-600, 601, 6.0); N, E = np.meshgrid(q, q, indexing='ij')
    h = np.maximum(-16.0 - 2e-4 * N, 3.5 - 0.11 * np.hypot(N - 40, E + 50)) + 0.0
    h = np.maximum(h, -4.0 - 0.06 * np.hypot(N + 170, E - 110))
    states = [SeaState(1.0, 6.0, 20.0, spreading=0, components=1)]
    world = World(16.0, Terrain((q[0], q[0]), 6.0, h))
    w = WaveField(states, 16.0); one = 2 * np.pi / 6.0
    w.omega[:] = w.omega_e[:] = one; w.k[:] = wave_number(np.array([one]), 16.0)
    w.local = WaveMap(w, world, states, most=310)
    n, e = np.meshgrid(np.linspace(-280, 280, 620), np.linspace(-215, 180, 440), indexing='ij')
    z = np.where(world.height(n, e) > -0.3, np.nan, w.elevation(n, e, 0.0)); print(np.nanmin(z), np.nanmax(z))
    f, ax = plain(W, H)
    top = np.nanpercentile(np.abs(z), 99)
    ax.contour(e, n, z, levels=np.linspace(0.12, 1.0, 5) * top, colors=['#4b8fb8'], linewidths=0.55, alpha=0.9)
    ax.contour(E, N, h, levels=[-0.3, 0.6, 1.5, 2.4], colors=['#d9b56a'], linewidths=0.9)
    ax.set(xlim=(-215, 180), ylim=(-279, 279))
    f.savefig(HERE / 'part7.svg', transparent=True); plt.close(f); print('   part7')


if __name__ == '__main__':
    want = sys.argv[1:]
    if not want or 'cover' in want:
        cover()
    if not want or 'maps' in want:
        contours('golden_gate', (37.8235, -122.475), (7400, 7400 * W / H), 10, 'part1')
        contours('monterey_canyon', (36.800, -121.845), (9400, 9400 * W / H), 25, 'part5')
        contours('maui', (20.868, -156.695), (9400, 9400 * W / H), 5, 'part6', lowest=-300)
    if not want or 'sea' in want:
        sea()
    if not want or 'rays' in want:
        rays()
    if not want or 'bend' in want:
        bend()
