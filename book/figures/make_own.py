"""Figures of part 6: own controller, own sensor, own vehicle. Run: python make_own.py [names]"""
from style import *
from oceantwin_core.scenario import load_scenario, run_scenario
from oceantwin_core.simulator import Simulator
from oceantwin_core.vehicles import load_vehicle

want = sys.argv[1:]
def on(name): return not want or name in want
deg = np.degrees
EXAMPLES = HERE.parent / 'examples'


if on('heading'):
    f, ax = fig(45, 1)
    ax.plot([0, 90], [45, 45], color=SOFT, lw=1, ls=(0, (6, 4)))
    for name, c, text in ((HERE.parents[1] / 'examples' / 'own_code.yaml', ORANGE, 'two parts, as in own_code.yaml'), (EXAMPLES / 'my_code.yaml', BLUE, 'with the third part')):
        d = run_scenario(str(name), duration=90).vehicles['boat']
        yaw = deg(d['euler'][:, 2]); s = d['time'] > 50
        print(text, yaw[s].mean(), yaw[s].std(), yaw.max())
        ax.plot(d['time'], yaw, color=c, lw=1.6)
        label(ax, 92, yaw[s].mean() + (3 if c == BLUE else -1), text)
    ax.set(xlim=(0, 132), xticks=range(0, 91, 15), ylim=(0, 56), xlabel='time (s)', ylabel='heading (degrees)', title='An Otter shall keep 45 degrees in waves of 0.5 m')

    save(f, 'own_heading')

if on('dye'):
    f, ax = fig(66, 1)
    r = run_scenario(str(EXAMPLES / 'dye_survey.yaml'))
    d, m = r.vehicles['boat'], r.own['boat', 'dye']
    t = np.array([x['time'] for x in m]); v = np.array([x['dye'] for x in m])
    n, e = (np.interp(t, d['time'], d['position'][:, i]) for i in (0, 1))
    print(r.metrics['boat'], len(m), v.max(), e[v.argmax()], n[v.argmax()])
    ax.plot(d['position'][:, 1], d['position'][:, 0], color='#c9d3da', lw=0.8, zorder=1)
    k = v > 2
    ax.scatter(e[~k], n[~k], color='#c9d3da', s=4, zorder=2, linewidths=0)
    s = ax.scatter(e[k], n[k], c=v[k], s=9, cmap=SEQ, vmin=-12, zorder=3, linewidths=0)
    ax.plot(-40, 60, '*', color=INK, ms=9); label(ax, -43, 66, 'pipe', ha='center')
    ax.set(aspect='equal', xlabel='east (m)', ylabel='north (m)', title='Dye measured on a survey')
    b = f.colorbar(s, ax=ax, shrink=0.85, pad=0.02); b.set_label('dye'); b.ax.set_ylim(0, None); b.outline.set_visible(False)
    save(f, 'own_dye')

if on('boat'):
    f, ax = fig(58, 2, gridspec_kw={'width_ratios': [1.25, 1]})
    boat = load_vehicle(str(EXAMPLES / 'workboat.yaml'))
    sim, log = Simulator(boat, dt=0.02), []
    for k in range(6000):
        sim.step([0, 1200, 0.0 if k < 2000 else np.radians(-35)])
        if k % 5 == 0:
            log.append((sim.t, *sim.position[:2], np.hypot(*sim.nu[:2])))
    t, n, e, u = np.array(log).T
    print('speed at 40 s', u[t <= 40][-1], 'in the turn', u[-1], 'diameter', np.ptp(n[-500:]))
    ax[0].plot(t, u, color=BLUE, lw=1.6); ax[0].axvline(40, color=SOFT, lw=1, ls=(0, (6, 4)))
    label(ax[0], 41.5, 4.75, 'drive to 35 degrees', color=SOFT)
    ax[0].set(xlabel='time (s)', ylabel='speed (m/s)', ylim=(0, 5), xlim=(0, 120), title='Full ahead, then a turn')
    k = t > 36
    ax[1].plot(e[k], n[k] - n[k][0], color=BLUE, lw=1.6)
    ax[1].set(aspect='equal', xlabel='east (m)', ylabel='north (m)', title='Track of the turn')
    save(f, 'own_boat')
