"""Figures of part 4: sensors, cameras, navigation, control, swarms and twin. Run: python make_control.py [names]"""
from style import *
from runs import run
from oceantwin_core.camera import Camera
from oceantwin_core.scenario import build_scenario, load_scenario

want = sys.argv[1:]
def on(name): return not want or name in want
deg = np.degrees


if on('sensors'):
    f, ax = fig(66, 2, gridspec_kw={'width_ratios': [1, 1.05]})
    c = load_scenario('harbor_passage')
    world, agents, _ = build_scenario(c)
    from oceantwin_core.agent import Agent
    a = Agent({'name': 'x', 'model': 'survey_boat', 'start': [0, 0, 0], 'heading': 0, 'sensors': {'radar': {'max_range': 700}}}, c['ocean'], 1, 0.02, world)
    a.sensors.others = [o.sim for o in agents.values()]
    m = a.sensors.measure(a.sim)['radar']
    p = m['points']
    print('radar echoes', len(p), 'others', {n: (o.name, o.sim.position.round(0)) for n, o in agents.items()})
    ax[0].plot(p[:, 1], p[:, 0], 'o', ms=2.2, color=BLUE, mec='none'); ax[0].plot(0, 0, '^', color=INK, ms=6)
    ax[0].set(title='Radar of a boat in harbor_passage', xlabel='east (m)', ylabel='north (m)', aspect='equal')
    label(ax[0], 40, -40, 'boat'); ax[0].set(xlim=(-560, 420), ylim=(-420, 560))
    c = load_scenario('maui')
    c['vehicles'] = [v for v in c['vehicles'] if v['name'] == 'boat']
    world, agents, _ = build_scenario(c)
    a = agents['boat']; m = a.sensors.measure(a.sim)['multibeam']
    p = m['points']; print('multibeam', len(p), a.sim.position, 'depth', p[:, 2].min(), p[:, 2].max(), 'width', np.ptp(p[:, 1]))
    for q in p[::3]:
        ax[1].plot([0, q[1]], [0, q[2]], color=BLUE, lw=0.5, alpha=0.55)
    ax[1].plot(p[:, 1], p[:, 2], 'o', color=ORANGE, ms=2.4, mec='none')
    ax[1].axhline(0, color=SOFT, lw=1, ls=(0, (6, 4)))
    ax[1].invert_yaxis(); ax[1].set(title='Multibeam below an Otter off Lahaina', xlabel='to starboard (m)', ylabel='depth (m)', aspect='equal')
    save(f, 'sensor_rays')

if on('camera'):
    c = load_scenario(str(HERE.parents[1] / 'examples' / 'find_buoys.yaml'))
    world, agents, _ = build_scenario(c)
    a = agents['boat']; s = a.sim; cam = a.cameras['camera']
    f, axes = fig(37, 1); ax = axes
    from oceantwin_core.structures import CATALOG
    far = s.position + np.array([1e5, 0, 0])
    (hx, hy), _ = cam.project([[1e6, 0, 0.0]], s.position, s.R)[0][0], 0
    ax.axhspan(hy, cam.height, color='#e6f0f8'); ax.axhline(hy, color=SOFT, lw=0.8)
    for b in cam.boxes(s):
        l, t, r, d = b['box']; col = RED if 'port' in b['label'] else GREEN
        ax.add_patch(plt.Rectangle((l, t), r - l, d - t, fill=False, ec=col, lw=1.2))
        label(ax, r + 6, 0.5 * (t + d), f"{b['distance']:.0f} m", fontsize=7.2)
        print(b['id'], b['label'], [round(x, 1) for x in b['box']], round(b['distance'], 1))
    print('focal', cam.focal, cam.position, 'horizon', hy)
    ax.set(aspect='equal', xlabel='x (pixels)', ylabel='y (pixels)', title='What the camera of find_buoys.yaml should see at the start'); ax.grid(False)
    ax.set(xlim=(300, 980), ylim=(345, 228))
    save(f, 'camera_boxes')

if on('navigation'):
    f, ax = fig(52, 1)
    ax.axvspan(50, 110, color='#eef0f2'); label(ax, 80, 1.88, 'no Doppler log', ha='center', color=SOFT)
    for n, c, t in (('dvl_only', ORANGE, 'without USBL'), ('dvl_usbl', BLUE, 'with USBL')):
        d = run(n)['vehicles']['rov']; e = np.linalg.norm(d['estimate'] - d['position'], axis=1)
        ax.plot(d['time'], e, color=c, label=t)
        for a, b in ((10, 50), (50, 110), (110, 150)):
            i = (d['time'] >= a) & (d['time'] < b); print(n, a, b, 'rms', np.sqrt(np.mean(e[i] ** 2)).round(3), 'max', e[i].max().round(3))
        print(n, run(n)['summary']['vehicles'])
    ax.set(title='Error of the estimated position of the ROV (m)', xlabel='time (s)', xlim=(0, 150), ylim=(0, 2)); ax.legend(loc='upper left')
    save(f, 'navigation_dvl')

if on('guidance'):
    f, ax = fig(62, 2, gridspec_kw={'width_ratios': [1, 1.1]})
    r = run('crab'); d = r['vehicles']['boat']; p = r['paths']['boat']
    ax[0].plot(p[:, 1], p[:, 0], color=SOFT, lw=1, ls=(0, (6, 4))); ax[0].plot(d['position'][:, 1], d['position'][:, 0], color=BLUE)
    for i in range(80, len(d['time']), 130):
        y, (n, e) = d['euler'][i, 2], d['position'][i, :2]
        ax[0].annotate('', (e + 7 * np.sin(y), n + 7 * np.cos(y)), (e - 3 * np.sin(y), n - 3 * np.cos(y)), arrowprops={'arrowstyle': '-|>', 'color': INK, 'lw': 0.9, 'mutation_scale': 7, 'shrinkA': 0, 'shrinkB': 0})
    ax[0].set(title='Track of the Otter', xlabel='east (m)', ylabel='north (m)', aspect='equal', xlim=(-22, 70), ylim=(-8, 122))
    ax[0].annotate('', (38, 30), (22, 30), arrowprops={'arrowstyle': '-|>', 'color': ORANGE, 'lw': 1.6}); label(ax[0], 22, 22, 'current 0.5 m/s')
    t = d['time']; yaw = deg(np.unwrap(d['euler'][:, 2])); v = np.column_stack([np.cos(d['euler'][:, 2]) * d['nu'][:, 0] - np.sin(d['euler'][:, 2]) * d['nu'][:, 1], np.sin(d['euler'][:, 2]) * d['nu'][:, 0] + np.cos(d['euler'][:, 2]) * d['nu'][:, 1]])
    course = deg(np.unwrap(np.arctan2(v[:, 1], v[:, 0])))
    i = (t > 3) & (t < 148)
    ax[1].plot(t[i], yaw[i], color=BLUE, label='heading'); ax[1].plot(t[i], course[i], color=ORANGE, label='course over ground')
    ax[1].set(title='Heading and course (deg)', xlabel='time (s)', xlim=(0, 150)); ax[1].legend(loc='lower right'); ax[1].set_yticks([-45, 0, 45, 90])
    save(f, 'guidance_crab')
    k = (d['position'][:, 0] > 40) & (d['position'][:, 0] < 95) & (np.abs(d['position'][:, 1]) < 5)
    print('on leg north: heading', yaw[k].mean(), 'course', course[k].mean(), 'cross track rms', np.sqrt(np.mean(d['position'][k, 1] ** 2)), 'speed', np.hypot(*v[k].T).mean(), r['summary']['vehicles'])

if on('swarm'):
    f, ax = fig(66, 2, gridspec_kw={'width_ratios': [1, 1.02]})
    r = run('school'); m = r['summary']['swarms']; print(m)
    names = list(r['vehicles'])
    t = r['vehicles'][names[0]]['time']
    lost = {4, 9}
    for i, n in enumerate(names):
        p = r['vehicles'][n]['position']
        ax[0].plot(p[:, 1], p[:, 0], color=ORANGE if i in lost else BLUE, lw=0.7, alpha=0.8)
    for q in (0, 100, 180, 259):
        k = np.searchsorted(t, q)
        for i, n in enumerate(names):
            p = r['vehicles'][n]['position'][min(k, len(t) - 1)]
            ax[0].plot(p[1], p[0], 'o', ms=3.2, color=ORANGE if i in lost else BLUE, mec='white', mew=0.4)
    ax[0].set(title='Twelve micro AUVs in formation', xlabel='east (m)', ylabel='north (m)', aspect='equal')
    r = run('search'); print(r['summary']['swarms'])
    for a, b in r['lanes']['survey_boat']:
        ax[1].plot([a[1], b[1]], [a[0], b[0]], color='#cfd6db', lw=2.4, solid_capstyle='butt', zorder=1)
    for i, n in enumerate(r['vehicles']):
        p = r['vehicles'][n]['position']
        ax[1].plot(p[:, 1], p[:, 0], color=ORANGE if i == 2 else BLUE, lw=0.8, zorder=2)
        if i == 2: ax[1].plot(p[-1, 1], p[-1, 0], 'X', color=ORANGE, ms=7, mec='white', zorder=5)
    ax[1].set(title='Six survey boats search an area', xlabel='east (m)', aspect='equal')
    save(f, 'swarm_tracks')
    f, ax = fig(38, 1); e = np.array(run('school')['swarm_error']['micro_auv']); ax.plot(e[:, 0], e[:, 1], color=BLUE); ax.set(title='Mean distance of the members from their places (m)', xlabel='time (s)', xlim=(0, e[-1, 0]), ylim=(0, None))
    save(f, 'swarm_error')

if on('colregs'):
    f, ax = fig(50, 4)
    for A, k, t in zip(ax, (1, 2, 3, 4), ('1: head-on', '2: from starboard', '3: overtaking', '4: from port')):
        r = run(f'imazu_{k:02d}'); reach = -r['vehicles']['own']['position'][0, 0]
        for n, d in r['vehicles'].items():
            p = d['position']; c = BLUE if n == 'own' else SOFT
            A.plot(p[:, 1], p[:, 0], color=c, lw=1.6 if n == 'own' else 1.1, zorder=3 if n == 'own' else 2)
            at = np.searchsorted(d['time'], np.linspace(0, d['time'][-1], 9)[:-1]); A.plot(p[at, 1], p[at, 0], 'o', ms=2.8, color=c, mec='white', mew=0.4, zorder=4)
        A.set(title=t, aspect='equal', xlim=(-300, 300), ylim=(-300, 300), xlabel='east (m)'); A.set_xticks([-200, 0, 200]); A.set_yticks([-200, 0, 200], [] if A is not ax[0] else None)
        A.title.set_fontsize(7.8)
        m = r['encounters'][0]; print(k, t, reach, m)
    ax[0].set_ylabel('north (m)')
    save(f, 'colregs_encounters')

if on('twin'):
    f, ax = fig(80, 1, 2, sharex=True, gridspec_kw={'height_ratios': [1.6, 1]})
    r = run('failure'); d = r['vehicles']['rov']; print(r['summary']['vehicles'])
    t = d['time']
    ax[0].axvline(60, color=SOFT, lw=1, ls=(0, (6, 4))); label(ax[0], 58.5, 1.0, 'thruster 2 stops', ha='right')
    found = list(r['summary']['vehicles']['rov']['detected_faults'].values())
    if found: ax[0].axvline(found[0], color=SOFT, lw=1, ls=(0, (6, 4))); label(ax[0], found[0] + 1.5, -0.17, f'found at {found[0]:.0f} s')
    for i in range(d['loss'].shape[1]):
        if i != 1: ax[0].plot(t, d['loss'][:, i], color='#b9c2c9', lw=1, label='other thrusters' if i == 0 else None)
    ax[0].plot(t, d['loss'][:, 1], color=ORANGE, label='thruster 2')
    ax[0].set(title='Estimated loss of each thruster', ylim=(-0.25, 1.12)); ax[0].legend(loc='center right')
    for i, c, n, true in ((0, BLUE, 'north', 0.2 * np.cos(np.radians(60))), (1, AQUA, 'east', 0.2 * np.sin(np.radians(60)))):
        ax[1].plot(t, d['current'][:, i], color=c); ax[1].plot([0, 210], [true] * 2, color=c, lw=0.8, ls=(0, (6, 4))); label(ax[1], 212, true + 0.004, n)
    ax[1].set(title='Estimated current (m/s). Dashed: mean current of the scenario', xlabel='time (s)', xlim=(0, 226), ylim=(-0.03, 0.22))
    save(f, 'twin_failure')
    e = np.linalg.norm(d['position'] - d['reference'][:, :3], axis=1)
    for a, b in ((20, 60), (60, 80), (80, 210)):
        i = (t >= a) & (t < b); print('path error', a, b, np.sqrt(np.mean(e[i] ** 2)), e[i].max())
    print('last losses', d['loss'][-1].round(2), 'sigma', d['loss_sigma'][-1].round(3))

if on('los'):
    f, ax = fig(58, 1, width=80)
    ax.plot([0, 0], [-0.6, 9.4], color=SOFT, lw=1.2); ax.plot([2.6, 0], [1.2, 7.2], color=ORANGE, lw=1.4)
    ax.plot([0, 2.6], [1.2, 1.2], color=SOFT, lw=0.8, ls=(0, (6, 4))); ax.plot([2.6, 2.6], [1.2, 5.7], color=SOFT, lw=0.8, ls=(0, (6, 4)))
    ax.plot(0, 7.2, 'o', color=ORANGE, ms=5); ax.plot([0, 0], [1.2, 7.2], color=NAVY, lw=2)
    a = np.arctan2(-2.6, 6.0); c, s = np.cos(a), np.sin(a)
    hull = np.array([[0.75, 0], [0.25, 0.27], [-0.65, 0.27], [-0.65, -0.27], [0.25, -0.27]])
    ax.fill(2.6 + hull[:, 0] * s + hull[:, 1] * c, 1.2 + hull[:, 0] * c - hull[:, 1] * s, color=BLUE, zorder=5)
    label(ax, 1.2, 0.72, '$y$', ha='center', fontsize=10); label(ax, -0.25, 4.2, 'Δ', ha='right', fontsize=10)
    label(ax, 0.3, 9.1, 'line between two points'); label(ax, 0.62, 6.35, 'wanted course'); label(ax, 0.35, 7.45, 'aim')
    t = np.linspace(np.pi / 2, np.pi / 2 - a, 30); ax.plot(2.6 + 2.6 * np.cos(t), 1.2 + 2.6 * np.sin(t), color=SOFT, lw=0.8); label(ax, 2.78, 4.1, 'arctan(y/Δ)', fontsize=8.5)
    ax.annotate('', (-1.5, 9.2), (-1.5, 8.0), arrowprops={'arrowstyle': '-|>', 'color': INK, 'lw': 1}); label(ax, -1.5, 7.6, 'N', ha='center')
    ax.set(aspect='equal', xlim=(-2, 6), ylim=(-0.8, 9.8)); ax.axis('off')
    save(f, 'guidance_los')
