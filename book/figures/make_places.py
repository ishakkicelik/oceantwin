"""Figures of part 5: maps of the three places, sections, climate, the harbour. Run: python make_places.py [names]"""
from style import *
from matplotlib.colors import BoundaryNorm, ListedColormap
from matplotlib import patheffects
from scipy.ndimage import gaussian_filter
from oceantwin_core.places import places
from oceantwin_core.scenario import load_scenario, build_scenario
from oceantwin_core.world import metres_per_degree

want = sys.argv[1:]
def on(name): return not want or name in want
HALO = [patheffects.withStroke(linewidth=2.2, foreground='white')]
LAND = LinearSegmentedColormap.from_list('land', ['#efe9dc', '#d8cdb4', '#b9aa8a'])
WATER = ['#e4f1fd', '#cce3fd', '#b3d5fb', '#9dc8f7', '#83baf4', '#6aabf1', '#4e9cee', '#338ced', '#2a7edd', '#2370cd', '#1d63bd', '#1757ac', '#124a95', '#0e3d7e']


def terrain(name):
    c = load_scenario(name)
    w, agents, _ = build_scenario(c)
    t = w.terrain
    n = t.origin[0] + t.spacing * np.arange(t.height.shape[0]); e = t.origin[1] + t.spacing * np.arange(t.height.shape[1])
    return c, w, agents, n, e, t.height


def draw(name, levels, lines, marks, title, high, height, legend='Depth below the water of the scenario (m)', bar=2000, more=None):
    c, w, agents, n, e, h = terrain(name)
    f, ax = plt.subplots(figsize=(133 / 25.4, height / 25.4))
    n, e = n / 1000, e / 1000; box = (e[0], e[-1], n[0], n[-1])
    dy, dx = np.gradient(gaussian_filter(h, 1.2), (n[1] - n[0]) * 1000)
    shade = np.clip(0.5 + 1.1 * (0.7 * dx - 0.7 * dy) / np.sqrt(1 + dx ** 2 + dy ** 2), 0, 1)  # light from the north-west
    land = LAND(np.clip(h / high, 0, 1))[..., :3] * (0.72 + 0.42 * shade[..., None])
    norm = BoundaryNorm(levels, len(levels) - 1); cmap = ListedColormap(WATER if len(levels) == len(WATER) + 1 else [SEQ(x) for x in np.linspace(0.1, 1, len(levels) - 1)])
    sea = cmap(norm(np.clip(-h, 0, levels[-1] - 1e-3)))[..., :3] * (0.86 + 0.28 * np.clip(0.5 + 3.0 * (shade - 0.5), 0, 1)[..., None])
    im = ax.imshow(np.clip(np.where((h > 0)[..., None], land, sea), 0, 1), origin='lower', extent=box, interpolation='bilinear')
    s = gaussian_filter(h, 2.0); k = slice(None, None, 3)
    cs = ax.contour(e[k], n[k], np.where(h[k, k] > 2, np.nan, -s[k, k]), levels=lines, colors=['#ffffff'], linewidths=0.45, alpha=0.75)
    [q.set_path_effects([patheffects.withStroke(linewidth=1.5, foreground='#ffffffcc')]) for q in ax.clabel(cs, lines[1::2], fmt='%d', fontsize=6.4, colors=INK)]
    ax.contour(e[k], n[k], s[k, k], levels=[0], colors=[INK], linewidths=0.6)
    for (x, y, text, how) in marks:
        ax.text(x, y, text, ha=how.get('ha', 'center'), va='center', fontsize=how.get('size', 7.8), style=how.get('style', 'normal'), color=INK, path_effects=HALO, rotation=how.get('turn', 0), zorder=9)
        if how.get('dot'):
            ax.plot(*how['dot'], how.get('mark', 'o'), ms=5, color=how.get('color', '#a81f63'), mec='white', mew=0.8, zorder=8)
    if more:
        more(ax, c, w, agents)
    x0, y0 = box[0] + 0.05 * (box[1] - box[0]), box[2] + 0.055 * (box[3] - box[2])
    b = bar / 1000
    ax.plot([x0, x0 + b], [y0, y0], color='white', lw=4.4, solid_capstyle='butt', zorder=8); ax.plot([x0, x0 + b], [y0, y0], color=INK, lw=2.4, solid_capstyle='butt', zorder=9); ax.plot([x0 + b / 2, x0 + b - 0.02], [y0, y0], color='white', lw=1.4, solid_capstyle='butt', zorder=10)
    ax.text(x0 + b / 2, y0 + 0.028 * (box[3] - box[2]), f'{b:g} km', ha='center', va='center', fontsize=7.4, path_effects=HALO, zorder=10)
    xn, yn = box[1] - 0.05 * (box[1] - box[0]), box[3] - 0.13 * (box[3] - box[2])
    ax.annotate('', (xn, yn + 0.085 * (box[3] - box[2])), (xn, yn), arrowprops={'arrowstyle': '-|>', 'color': INK, 'lw': 1.4, 'path_effects': HALO}, zorder=10); ax.text(xn, yn - 0.025 * (box[3] - box[2]), 'N', ha='center', va='center', fontsize=8.6, fontweight='semibold', path_effects=HALO)
    ax.set(title=title, xlabel='east (km)', ylabel='north (km)', aspect='equal', xlim=box[:2], ylim=box[2:]); ax.grid(False)
    bar_ = f.colorbar(matplotlib.cm.ScalarMappable(norm, cmap), ax=ax, location='bottom', fraction=0.045, aspect=55, pad=0.02, ticks=levels[::2] if len(levels) > 9 else levels)
    bar_.set_label(legend); bar_.outline.set_visible(False); bar_.ax.tick_params(length=0)
    lat, lon = w.terrain.place; a, b = metres_per_degree(lat)
    print(name, 'origin', lat, lon, 'metres per degree', a, b, 'deepest', -h.min(), 'highest', h.max(), 'level', load_scenario(name).get('time'))
    save(f, f'map_{name}', dpi=260)


def bridge(ax, c, w, agents):
    b = next(x for x in c['world']['structures'] if x['type'] == 'bridge')
    p, q = np.array(b['from']) / 1000, np.array(b['to']) / 1000
    ax.plot([p[1], q[1]], [p[0], q[0]], color='#a81f63', lw=1.8, zorder=7)
    for t in b['towers']:
        x = p + t * (q - p); ax.plot(x[1], x[0], 's', ms=3.2, color='#a81f63', mec='white', mew=0.5, zorder=8)
    path = np.array(next(v for v in c['vehicles'] if v['name'] == 'cargo')['mission']['points'])[:, :2] / 1000
    ax.plot(path[:, 1], path[:, 0], color=ORANGE, lw=1.4, zorder=7)


def tracks(ax, c, w, agents):
    for n, col in zip(('auv', 'boat'), (ORANGE, YELLOW)):
        v = next(v for v in c['vehicles'] if v['name'] == n); path = np.array(v['mission']['points'])[:, :2] / 1000
        ax.plot(path[:, 1], path[:, 0], color=col, lw=1.4, zorder=7)


if on('golden_gate'):
    draw('golden_gate', [0, 5, 10, 15, 20, 30, 40, 50, 60, 70, 80, 90, 100, 110, 120], [10, 20, 30, 50, 70, 90, 110],
         [(-4.35, 2.4, 'Marin Headlands', {'size': 8.6}), (0.4, -3.0, 'San Francisco', {'size': 8.6}), (3.26, 1.12, 'Alcatraz', {}), (-1.42, -0.78, 'Golden Gate Bridge', {'ha': 'left'}), (-3.22, -0.3, 'route of the ship', {'ha': 'right'})],
         'Golden Gate', 330, 112, more=bridge)
if on('monterey_canyon'):
    draw('monterey_canyon', [0, 10, 20, 40, 60, 80, 100, 130, 160, 200, 240, 280, 320, 380, 440], [20, 50, 100, 150, 200, 300, 400],
         [(3.85, 1.35, 'Moss Landing', {'ha': 'center'}), (-2.2, -1.2, 'Monterey Canyon', {'style': 'italic', 'size': 8.6}), (-0.42, 0.2, 'AUV', {'ha': 'right'}), (0.02, -0.35, 'boat', {'ha': 'left'})], 'Monterey Canyon', 60, 152, more=tracks)
if on('maui'):
    draw('maui', [0, 5, 10, 15, 20, 25, 30, 35, 40, 45, 50, 60, 70, 80, 90], [10, 20, 30, 40, 50, 60, 70, 80],
         [(2.9, 1.1, 'Lahaina', {'size': 8.6}), (-2.6, -2.6, 'Auau Channel', {'style': 'italic', 'size': 8.6}), (0.55, 1.55, 'survey of the\nscenario', {'dot': (0.76, 1.8), 'ha': 'right'})], 'Lahaina, Maui', 380, 152)

if on('sections'):
    f, ax = fig(56, 2, gridspec_kw={'width_ratios': [1, 1.15]})
    c, w, a, *_ = terrain('golden_gate'); b = c['world']['structures'][0]; p, q = np.array(b['from'], float), np.array(b['to'], float)
    L = np.linalg.norm(q - p); s = np.linspace(-0.02, 1.02, 700); h = w.height(p[0] + s * (q - p)[0], p[1] + s * (q - p)[1])
    ax[0].fill_between(s * L, h, -130, color='#d9d2c3', lw=0); ax[0].fill_between(s * L, h, 0, where=h < 0, color='#cce3fd', lw=0); ax[0].plot(s * L, h, color=INK, lw=1)
    ax[0].plot([0, L], [67.8, 67.8], color='#a81f63', lw=1.4)
    for t in b['towers']: ax[0].plot([t * L] * 2, [w.height(*(p + t * (q - p))[:, None])[0], 227], color='#a81f63', lw=2)
    ax[0].set(title='Below the Golden Gate Bridge', xlabel='distance from the south end (m)', ylabel='height (m)', xlim=(-30, L + 30), ylim=(-130, 240)); print('deepest below the bridge', h.min(), 'length', L, 'main span', (b['towers'][1] - b['towers'][0]) * L)
    c, w, a, n, e, z = terrain('monterey_canyon'); x = -2000.0; m = np.linspace(-3000, 3000, 900); h = w.height(m, np.full(m.size, x))
    ax[1].fill_between(m / 1000, h, -420, color='#d9d2c3', lw=0); ax[1].fill_between(m / 1000, h, 0, color='#cce3fd', lw=0); ax[1].plot(m / 1000, h, color=INK, lw=1); ax[1].set(title='Across Monterey Canyon', xlabel='north (km)', ylabel='height (m)', xlim=(-3, 3), ylim=(-420, 20)); print('canyon', h.min(), h.max())
    save(f, 'place_sections')

if on('climate'):
    P = places(); f, ax = fig(98, 2, 2, sharex=True); m = np.arange(12); names = (('golden_gate', 'Golden Gate', BLUE), ('monterey_canyon', 'Monterey', ORANGE), ('maui', 'Maui', AQUA))
    for A, k, t, top in zip(ax.ravel(), ('hs', 'tp', 'wind', 'temperature'), ('Significant wave height (m)', 'Peak period (s)', 'Wind speed (m/s)', 'Water temperature (°C)'), (2.5, 17, 7.2, 31)):
        for n, label_, col in names:
            A.plot(m, P[n][k], color=col, marker='o', ms=3, mec='white', mew=0.5, label=label_)
        A.set(title=t, ylim=(0, top), xlim=(-0.3, 11.3)); A.set_xticks(m, list('JFMAMJJASOND'))
    ax[0, 1].legend(loc='lower left', ncols=3, columnspacing=1.0, handlelength=1.4)
    save(f, 'place_climate')

if on('harbor'):
    c = load_scenario('harbor_passage'); w, agents, _ = build_scenario(c); t = w.terrain
    n = np.arange(-560, 720, 3.0); e = np.arange(-618, 700, 3.0); N, E = np.meshgrid(n, e, indexing='ij'); h = w.height(N.ravel(), E.ravel()).reshape(N.shape)
    # north is to the left, so that the picture is wide: x = north, y = east downwards
    f, ax = plt.subplots(figsize=(133 / 25.4, 128 / 25.4)); levels = [0, 3, 6, 9, 12, 15, 18, 21, 24]; cmap = ListedColormap(WATER[1:9]); norm = BoundaryNorm(levels, 8)
    dy, dx = np.gradient(gaussian_filter(h, 1.5), 3.0); shade = np.clip(0.5 + 1.1 * (0.7 * dx - 0.7 * dy) / np.sqrt(1 + dx ** 2 + dy ** 2), 0, 1)
    rgb = np.where((h > 0)[..., None], LAND(np.clip(h / 60, 0, 1))[..., :3] * (0.76 + 0.36 * shade[..., None]), cmap(norm(np.clip(-h, 0, 23.9)))[..., :3])
    ax.imshow(np.clip(rgb, 0, 1), origin='lower', extent=(e[0], e[-1], n[0], n[-1]), interpolation='bilinear'); ax.contour(e, n, h, levels=[0], colors=[INK], linewidths=0.6)
    s = w.solids
    for ct, half, R in zip(s.center, s.half, s.R):
        q = np.array([[1, 1], [1, -1], [-1, -1], [-1, 1]]) * half[:2] @ R[:2, :2].T + ct[:2]; ax.fill(q[:, 1], q[:, 0], color='#4a4f55', lw=0, zorder=4)
    for k in c['world']['structures']:
        if k['type'] == 'breakwater': q = np.array(k['points']); ax.plot(q[:, 1], q[:, 0], color='#4a4f55', lw=2.6, zorder=4)
        if k['type'] == 'buoy': ax.plot(k['at'][1], k['at'][0], 'o', ms=4.6, color=RED if k['mark'] == 'port' else GREEN, mec='white', mew=0.7, zorder=6)
        if k['type'] == 'lighthouse': ax.plot(k['at'][1], k['at'][0], '*', ms=9, color=YELLOW, mec=INK, mew=0.5, zorder=6)
    for v, col in zip(c['vehicles'], (ORANGE, MAGENTA)):
        q = np.array(v['mission']['points'], float); ax.plot(q[:, 1], q[:, 0], color=col, lw=1.5, zorder=5)
    for x, y, text, ha in ((-480, 170, 'island', 'center'), (-110, 184, 'bridge', 'center'), (300, 138, 'port', 'center'), (90, -402, 'breakwater', 'center'), (430, 420, 'town', 'center'), (-28, -520, 'container ship', 'right'), (72, -62, 'survey boat', 'left')):
        ax.text(x, y, text, ha=ha, va='center', fontsize=7.8, color=INK, path_effects=HALO, zorder=9)
    ax.set(title='The harbour of harbor_passage', xlabel='east (m)', ylabel='north (m)', aspect='equal', xlim=(e[0], e[-1]), ylim=(n[0], n[-1])); ax.grid(False)
    b = f.colorbar(matplotlib.cm.ScalarMappable(norm, cmap), ax=ax, location='right', fraction=0.035, aspect=40, pad=0.02, ticks=levels, shrink=0.82); b.set_label('Depth (m)'); b.outline.set_visible(False); b.ax.tick_params(length=0); b.ax.invert_yaxis()
    save(f, 'map_harbor', dpi=260)
