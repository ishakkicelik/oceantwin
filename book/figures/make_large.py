"""Figures of the sections on large angles, roll damping and the cable. Run: python make_large.py [names]"""
from style import *
from matplotlib.colors import ListedColormap
from oceantwin_core.ocean import Ocean
from oceantwin_core.roll import RollMotion, decay_test, fit_decay
from oceantwin_core.simulator import Simulator
from oceantwin_core.tether import Tether
from oceantwin_core.vehicles import load_vehicle

want = sys.argv[1:]
def on(name): return not want or name in want


def push(share, **change):
    """Heel in deg of the survey boat under a moment that grows in 20 s to a share of the largest righting moment."""
    v = load_vehicle('survey_boat', **change)
    top = v.weight * load_vehicle('survey_boat').righting.largest
    s, rows = Simulator(v, Ocean(), 0.02), []
    while s.t < 60.0 and s.capsized is None:
        s.pulls[0] = np.array([0.0, 0.0, 0.0, share * top * min(s.t / 20.0, 1.0), 0.0, 0.0])
        s.step()
        rows.append((s.t, np.degrees(s.euler[0])))
    return np.array(rows), s.capsized


if on('capsize'):
    f, ax = fig(62, 2, gridspec_kw={'width_ratios': [1.15, 1]})
    a = np.linspace(0, 120, 481)
    for n, c, t in (('supply_vessel', BLUE, 'supply vessel'), ('container_ship', AQUA, 'container ship'), ('survey_boat', ORANGE, 'survey boat'), ('otter', INK, 'Otter')):
        v = load_vehicle(n)
        gz = np.array([v.righting_arm(np.radians(q)) for q in a])
        q = gz / v.righting.largest; i = q > -0.98
        ax[0].plot(a[i], q[i], color=c, label=t)
        print(n, 'GM', round(v.gm, 3), 'largest', round(v.righting.largest, 3), 'm at', a[gz.argmax()], 'vanishing', round(np.degrees(v.righting.vanishing), 1), 'depth', v.cfg.get('depth'))
    ax[0].axhline(0, color=SOFT, lw=0.8)
    ax[0].set(title='Righting arm over its largest value', xlabel='heel (deg)', xlim=(0, 120), ylim=(-1.0, 1.1)); ax[0].legend(loc='lower left')
    for share, c in ((0.8, BLUE), (1.2, ORANGE)):
        r, over = push(share)
        ax[1].plot(r[:, 0], r[:, 1], color=c, label=f'{share:g} of the largest moment'); print(share, 'capsized', over, 'last heel', r[-1])
        if over is not None: ax[1].plot(*r[-1], 'X', color=c, ms=7, mec='white')
    r, over = push(1.2, stability='linear'); print('linear 1.2', over, r[-1])
    ax[1].plot(r[:, 0], r[:, 1], color=SOFT, lw=1, ls=(0, (6, 4)), label='1.2, linear stability')
    ax[1].set(title='Heel of the survey boat (deg)', xlabel='time (s)', xlim=(0, 60), ylim=(0, 80)); ax[1].legend(loc='center right', bbox_to_anchor=(1.0, 0.62))
    save(f, 'motion_capsize')

if on('rolltest'):
    f, ax = fig(54, 2, gridspec_kw={'width_ratios': [1.35, 1]})
    v = load_vehicle('survey_boat', roll_damping={'linear': 0.25, 'quadratic': 0.3}); r = RollMotion.of(v)
    t, x = decay_test(v, 20.0, 14.0)
    t, x = t[::5], x[::5] + np.radians(0.3) * np.random.default_rng(1).normal(size=len(t[::5]))
    d = fit_decay(t, x, v.righting.heel, v.righting.gz / v.gm)
    print('given', r.w, r.a, r.b, 'found', d.values.round(3), '+-', d.sigma.round(3), 'error deg', np.degrees(d.error).round(3))
    ax[0].plot(t, np.degrees(x), 'o', color=ORANGE, ms=2.6, mew=0, label='recorded')
    ax[0].plot(t, np.degrees(d.model), color=BLUE, label='equation with the values found')
    ax[0].set(title='Roll of the survey boat (deg)', xlabel='time (s)', xlim=(0, 14)); ax[0].legend(loc='upper right')
    a = np.linspace(0, 30, 61)
    ax[1].plot(a, [100 * r.ratio(np.radians(q)) for q in a], color=INK, lw=1, ls=(0, (6, 4)), label='given')
    found = RollMotion(d.values[0], tuple(d.values[1:]))
    ax[1].plot(a, [100 * found.ratio(np.radians(q)) for q in a], color=BLUE, label='found')
    ax[1].set(title='Damping ratio (%)', xlabel='amplitude of the roll (deg)', xlim=(0, 30), ylim=(0, None)); ax[1].legend(loc='lower right')
    save(f, 'motion_rolltest')

if on('safe'):
    f, ax = fig(60, 3)
    small, full = (RollMotion.of(load_vehicle('supply_vessel', damping_ratios=[0.3, z, 0.3])) for z in (0.05, 0.15))
    T, H = round(small.period, 1), 12.0
    _, x, w = small.curve()
    for a, h in zip(ax, (0.0, H)):
        p, q, ok = small.safe_map(h, T, points=301)
        a.imshow(ok, origin='lower', aspect='auto', cmap=ListedColormap(['#e6e2da', BLUE]), vmin=0, vmax=1, interpolation='nearest', extent=[*np.degrees(p[[0, -1]]), *np.degrees(q[[0, -1]])])
        for way in (1, -1): a.plot(np.degrees(x), way * np.degrees(w), color=INK, lw=0.9)
        a.set(xlabel='roll angle (deg)', title='Calm water' if h == 0 else f'Waves of {h:g} m'); a.grid(False)
    ax[0].set(ylabel='roll rate (deg/s)')
    top = 23.0; hs = np.linspace(0, top, 24)
    for m, c, t in ((small, BLUE, '0.05'), (full, ORANGE, '0.15')):
        s = 100 * m.safe_share(hs, T, points=81); crit = m.critical_height(T)
        ax[2].plot(hs, s, color=c); print(t, 'breaks up from', crit, dict(zip(hs, s.round(1))))
        if crit < top: ax[2].axvline(crit, color=c, lw=0.9, ls=(0, (3, 3)))
    ax[2].set(title='Safe states (%)', xlabel='wave height (m)', xlim=(0, top), ylim=(0, 105))
    ax[2].text(8.4, 16, 'damping\nratio 0.05', ha='left', va='center'); ax[2].text(22.6, 84, 'ratio 0.15', ha='right', va='center')
    print('period', T, 'length', 9.81 * T * T / 2 / np.pi)
    save(f, 'motion_safe')

if on('tether'):
    f, ax = fig(54, 2)
    for long, c in ((30.0, SOFT), (33.0, AQUA), (40.0, BLUE), (50.0, ORANGE)):
        t = Tether({'to': [0, 0, 0], 'length': long})
        a, b = np.zeros(3), np.array([25.0, 0.0, 15.0])
        t.lay(a, b, np.array([0.0, 1.0, 0.0]))
        for _ in range(int(80 / 0.05)):
            ends = t.step(0.05, a, np.zeros(3), b, np.zeros(3), current=lambda z: np.tile([0.0, 0.5, 0.0], (len(z), 1)))
        p = t.positions
        ax[0].plot(p[:, 0], p[:, 1], color=c, label=f'{long:g} m'); print(long, 'pull on the ROV', np.linalg.norm(ends[1]).round(2), 'N, bow', p[:, 1].max().round(2), 'tension', t.tension.max().round(2))
    ax[0].plot([0, 25], [0, 0], 'o', color=INK, ms=4); label(ax[0], 0.4, -2.2, 'boat'); label(ax[0], 22.5, -2.2, 'ROV')
    ax[0].set(title='Cables of four lengths from above', xlabel='north (m)', ylabel='east (m)', aspect='equal', xlim=(-3, 38), ylim=(-4, 20)); ax[0].legend(loc='upper right')
    v = np.linspace(0, 1.2, 7); pull = []
    for q in v:
        t = Tether({'to': [0, 0, 0], 'length': 40.0}); a, b = np.zeros(3), np.array([25.0, 0.0, 15.0]); t.lay(a, b, np.array([0.0, 1.0, 0.0]))
        for _ in range(int(80 / 0.05)):
            ends = t.step(0.05, a, np.zeros(3), b, np.zeros(3), current=lambda z: np.tile([0.0, q, 0.0], (len(z), 1)))
        pull.append(np.linalg.norm(ends[1]))
    ax[1].plot(v, pull, 'o-', color=BLUE, ms=3); ax[1].set(title='Pull on the ROV (N)', xlabel='current (m/s)', xlim=(0, 1.2), ylim=(0, None))
    print('pull', dict(zip(v.round(2), np.round(pull, 1))))
    save(f, 'motion_tether')
