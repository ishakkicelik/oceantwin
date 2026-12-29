"""Figures and numbers of the chapter on ships near the ground, walls and each other. Run: python make_shallow.py"""
import sys

from style import *
from oceantwin_core.ocean import Ocean
from oceantwin_core.simulator import Simulator
from oceantwin_core.vehicles import load_vehicle
from oceantwin_core.wake import GRAVITY, Hull, Neighbors, bow_wave, critical_froude, measured_height, shallow_resistance, sinkage


def moving(name, speed, depth=np.inf, run=4000.0, down=0.0):
    h = Hull(load_vehicle(name))
    h.update((0.0, 0.0, down), np.array([speed, 0.0]), np.zeros(2), 0.0, depth, 0.0)
    h.run = run
    return h


def surface(h, x, y):
    """Waves at the points x (along the course) and y (to starboard)."""
    return h.surface(x.ravel(), y.ravel(), 0.0).reshape(x.shape)


def pattern():
    f, ax = fig(100, 1, 2, sharex=True)
    x, y = np.meshgrid(np.linspace(-520, 60, 580), np.linspace(-110, 110, 220))
    for a, depth, t, top in ((ax[0], np.inf, 'Deep water: height (m)', 0.15), (ax[1], 8.0, 'Water of 8 m: height (m)', 0.6)):
        h = moving('supply_vessel', 7.0, depth)
        z = surface(h, x, y)
        im = a.imshow(z, extent=(-520, 60, 110, -110), cmap=DIV, vmin=-top, vmax=top, interpolation='bilinear')
        q = np.linspace(-0.5, 0.5, 40); half = 0.5 * h.width * (1 - (2 * q) ** 2) ** 0.6
        a.fill(np.r_[q, q[::-1]] * h.length, np.r_[half, -half[::-1]], color=NAVY, lw=0)
        a.set(title=t, ylabel='to starboard (m)', xlim=(-520, 60)); a.grid(False)
        c = f.colorbar(im, ax=a, shrink=0.95, pad=0.02); c.outline.set_visible(False)
        print(t, 'edge deg', np.degrees(np.arctan(h.table.edge)), 'Fh', 7 / np.sqrt(9.81 * depth) if np.isfinite(depth) else 0, 'most', np.abs(z).max(), 'reach', h.reach)
    ax[1].set_xlabel('distance from the middle of the ship (m)')
    save(f, 'wake_pattern')


def heights():
    f, ax = fig(54, 2)
    U = np.linspace(0.5, 11, 120)
    for n, c, t, last in (('supply_vessel', BLUE, 'supply vessel', 8.0), ('container_ship', ORANGE, 'container ship', 11.0)):
        h = Hull(load_vehicle(n)); u = U[U <= last]
        y = [measured_height(q, h.length, h.draft, h.block, h.entrance) for q in u]
        ax[0].plot(u, y, color=c); label(ax[0], u[-1] - 0.35, y[-1] * 0.97, t, ha='right')
        print(n, 'block', h.block, 'at 5 and 7 m/s', [measured_height(q, h.length, h.draft, h.block, h.entrance) for q in (5., 7.)])
    ax[0].set(title='Highest ship wave (m)', xlabel='speed (m/s)', xlim=(0, 11.2), ylim=(0, None))
    h = Hull(load_vehicle('container_ship')); u = np.linspace(0, 8, 200)
    for m, c, t in ((0.0, BLUE, 'open water'), (0.1306, ORANGE, 'channel of 145 m')):
        y = np.array([sinkage(q, 11.5, h.length, h.volume, h.block, m)[0] for q in u])
        ax[1].plot(u, y, color=c)
        print(t, 'critical', critical_froude(m), critical_froude(m) * np.sqrt(9.81 * 11.5), 'bow, stern at 4.5, 6, 7', [sinkage(q, 11.5, h.length, h.volume, h.block, m) for q in (4.5, 6., 7.)])
    ax[1].axhline(11.5 - 8.5, color=SOFT, lw=0.8, dashes=(6, 4)); label(ax[1], 0.1, 2.86, 'water below the keel at rest', va='top')
    ax[1].set(title='Sinkage of the bow (m)', xlabel='speed (m/s)', ylim=(0, 3.3), xlim=(0, 8))
    label(ax[1], 7.9, 0.3, 'open water', ha='right'); label(ax[1], 7.9, 1.29, 'channel 145 m wide', ha='right')
    save(f, 'squat')
    print('blockage of a channel 145 m wide', 0.98 * 25.4 * 8.5 / (145 * 11.5))
    print('resistance increase', shallow_resistance(8.5, 11.5), shallow_resistance(8.5, 17.0))


def suction():
    f, ax = fig(54, 2)
    v = load_vehicle('container_ship')
    near = Neighbors(v, {'shallow': False, 'slamming': False}); h = near.hull
    sim = Simulator(v, Ocean(), 0.02, velocity=(5.0, 0, 0, 0, 0, 0))
    from oceantwin_core.world import World
    sim.ocean.world = World(None, None, [{'type': 'quay', 'from': [-9000, 900], 'to': [9000, 900], 'width': 30, 'land': 'right'}])
    d = np.unique(np.r_[np.linspace(14, 50, 19), np.linspace(50, 150, 21)]); y = []
    for depth in (np.inf, 11.5):
        sim.ocean.depth_at = lambda n, e, q=depth: q
        row = []
        for q in d:
            near.reset(); near._find_walls = lambda *a, q=q: np.array([np.full(h.x.size, np.inf), np.full(h.x.size, q)])
            near.update(sim); row.append(near.force[1] / 1e3)
        y.append(row)
    ax[0].plot(d - 12.7, y[1], color=ORANGE); ax[0].plot(d - 12.7, y[0], color=BLUE)
    label(ax[0], 14, np.interp(26, d, y[1]) + 25, 'water of 11.5 m'); label(ax[0], 1.5, 30, 'deep')
    ax[0].set(title='Pull of a wall at 5 m/s (kN)', xlabel='free water beside the ship (m)', xlim=(0, 100), ylim=(0, None))
    print('wall', dict(zip(d, y[1])), dict(zip(d, y[0])))
    # A container ship passes the supply vessel, 56 m from track to track, both with their bows ahead
    w = Neighbors(load_vehicle('supply_vessel')); other = moving('container_ship', 4.5, 11.5)
    w.others = [other]
    s = np.linspace(-250, 250, 201); out = []
    for q in s:
        other.north = q; w.force[:] = 0.0
        w._pressure(np.array([0.0, 50.0, 0.0]), 1.0, 0.0, 0.0); out.append(w.force.copy())
    out = np.array(out)
    ax[1].axhline(0, color=AXIS, lw=0.6); ax[1].plot(s, out[:, 1] / 1e3, color=BLUE)
    i, j = np.argmin(out[:, 1]), np.argmax(out[:, 5])
    ax[1].set(title='Side force while a ship passes (kN)', xlabel='place of the passing ship (m)', xlim=(-250, 250))
    print('passing: side', out[:, 1].min() / 1e3, out[:, 1].max() / 1e3, 'moment', out[:, 5].min() / 1e6, out[:, 5].max() / 1e6)
    save(f, 'suction')


def art():
    from scipy.ndimage import gaussian_filter
    h = moving('supply_vessel', 7.6)
    x, y = np.meshgrid(np.linspace(-590, 90, 850), np.linspace(-310, 170, 600))
    z = gaussian_filter(surface(h, x, y), 3.0)
    f = plt.figure(figsize=(170 / 25.4, 240 / 25.4), layout='none'); a = f.add_axes([0, 0, 1, 1]); a.axis('off')
    levels = np.array([0.02, 0.05, 0.08, 0.12, 0.17, 0.23])
    a.contour(y, x, z, levels=levels, colors=['#4b8fb8'], linewidths=0.75, alpha=0.9)
    a.contour(y, x, z, levels=-levels[::-1], colors=['#2c6488'], linewidths=0.55, alpha=0.85, linestyles='solid')
    q = np.linspace(-0.5, 0.5, 60); half = 0.5 * h.width * (1 - (2 * q) ** 2) ** 0.6
    a.fill(np.r_[half, -half[::-1]], np.r_[q, q[::-1]] * h.length, color='#d9b56a', lw=0)
    a.set(xlim=(-310, 170), ylim=(-590, 90)); f.savefig(HERE / 'part3.svg', transparent=True); plt.close(f); print('   part3')


for name in sys.argv[1:] or ('pattern', 'heights', 'suction', 'art'):
    globals()[name]()
print('bow wave of the container ship at 7 m/s', bow_wave(7.0, 8.5, 0.18), 'survey boat at 3', bow_wave(3.0, 0.28, 2 * 1.3 / 4.2))
