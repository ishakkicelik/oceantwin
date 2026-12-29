"""Figures and numbers of the chapter on platforms. Run: python make_offshore.py, or with the names of some figures: lines turbine waves rov usv.
The two inspections need about ten minutes the first time, then their results are kept in the folder of runs.py."""
import pickle
import sys
import time

from style import *
from runs import KEEP
from oceantwin_core.floating import Floater
from oceantwin_core.mooring import Mooring
from oceantwin_core.ocean import Ocean
from oceantwin_core.offshore import response
from oceantwin_core.simulator import Simulator
from oceantwin_core.turbine import Turbine
from oceantwin_core.vehicles import load_config

# J. Jonkman et al., NREL/TP-500-38060, 2009, table 7-1: wind in m/s and pitch in deg
PITCH = ((11.4, 0.0), (12, 3.83), (13, 6.60), (14, 8.70), (15, 10.45), (16, 12.06), (17, 13.54), (18, 14.92), (19, 16.23), (20, 17.47), (21, 18.70),
         (22, 19.94), (23, 21.18), (24, 22.35), (25, 23.47))
# The same report, figure 9-1, read from the graph: wind in m/s and force in the shaft in kN
THRUST = ((5, 272), (8, 474), (10, 695), (11, 787), (11.4, 806), (12, 687), (13, 604), (15, 523), (18, 442), (20, 423), (25, 372))
# C. H. Kim and F. Chou, SIT-OE-71-8, 1971, figures 7d and 8c, head waves, read from the graphs: period in s, m per m of wave amplitude
HEAVE = ((10, .17), (12, .35), (14, .39), (16, .38), (16, .40), (18, .25), (18, .27), (19, .50), (19, .60), (20.1, 1.17), (20.1, 1.00), (20.1, .95), (21, 1.10),
         (21.4, 1.40), (22, 1.35), (22, 1.37), (22.8, 1.27), (23, 1.25), (23.9, 1.20))
# The same report, figure 7e, degrees per ft, and the surge that the report itself calculated, squares in figure 8c
TILT = ((8, .038), (10, .125), (12, .172), (14, .170), (14, .148), (16, .139), (16, .114), (18, .115), (18, .084), (19, .090), (19, .077), (20.2, .052), (20.2, .042),
        (21, .078), (21.4, .068), (22.1, .094), (22.1, .088), (22.2, .080), (22.8, .121), (23.1, .102), (24, .100))
THEIRS = ((10, .13), (12, .32), (14, .59), (18, .87), (20, .89), (22, .89), (24, .90), (26, .91))
SURGE = ((10, .17), (12, .28), (14, .45), (14, .48), (16, .44), (16, .58), (18, .46), (18, .76), (19, .79), (19, .87), (20.1, .99), (20.1, .86), (20.1, .80),
         (20.9, .91), (21.3, .87), (22, 1.15), (22, .98), (22, .87), (22.7, 1.01), (22.9, .88), (23.9, 1.09))


def case(name):
    """One full run of an inspection with the points of its sensor."""
    file = KEEP / f'{name}.pkl'
    if file.is_file():
        return pickle.loads(file.read_bytes())
    import oceantwin_core.inspection as ins
    from oceantwin_core.scenario import load_scenario, run_scenario
    kept, scans, look = {}, [], ins.TowerInspection._scan
    for C in (ins.LineInspection, ins.TowerInspection):
        def join(self, agents, old=C.join):
            kept['mission'] = self
            return old(self, agents)
        C.join = join

    def scan(self, state, sim):
        s, before = self.agent.measurements.get('lidar'), self.scans
        look(self, state, sim)
        if self.scans > before:
            q, g = state.position + s['points'] @ state.R.T, self.rig.sim
            scans.append((sim.t, ((q - g.position) @ g.R).astype(np.float32)))
    ins.TowerInspection._scan = scan
    start = time.time()
    r = run_scenario(load_scenario(name))
    m = kept['mission']
    d = {'summary': r.summary(), 'metrics': m.metrics(), 'vehicles': r.vehicles, 'scans': scans, 'seconds': time.time() - start, 'events': m.events}
    if isinstance(m, ins.LineInspection):
        d['clouds'], d['lines'] = [np.array(c) for c in m.clouds], []
        for q, c in zip(m.results, d['clouds']):
            k = q['line'] - 1
            top, foot = c[:, 4:7].mean(0), m.mooring.lines[k].design
            x, z, way = np.hypot(*(foot - top)[:2]), foot[2] - top[2], (foot - top)[:2]
            d['lines'].append({'top': top, 'drawing': m._shape(k, x, z, way), 'fit': m._shape(k, x - q['slip_of_anchor_m'], z, way), 'true': np.array(m.mooring.points()[k])})
    else:
        d['lean'], d['axes'] = np.array(m.lean), np.array(m.axes)
    KEEP.mkdir(parents=True, exist_ok=True)
    file.write_bytes(pickle.dumps(d))
    return d


def lines():
    """Shape of the lines of the spar at three places, and the force that brings it back."""
    c = load_config('oc3_hywind')
    sim = Simulator(Floater(c), Ocean(seabed_depth=c['depth']), 0.05)
    m = Mooring({**c['mooring'], 'model': 'static'}, sim)
    f, ax = fig(62, 2, gridspec_kw={'width_ratios': [1.45, 1]})
    for k, (off, color) in enumerate(((0.0, BLUE), (-20.0, AQUA), (-40.0, ORANGE))):
        for q in m.lines[:1]:
            p = np.array([off, 0.0, 0.0]) + q.at
            s = q.points(p, 200)
            away = np.hypot(*(s[:, :2] - q.anchor[:2]).T)
            ax[0].plot(away, s[:, 2], color=color, label=f'{abs(off):.0f} m')
    ax[0].axhline(c['depth'], color=AXIS, lw=0.8)
    ax[0].set(xlabel='distance from the anchor (m)', ylabel='depth (m)', ylim=(335, 0), xlim=(-20, 920), title='The line ahead')
    ax[0].legend(title='platform moved away\nfrom the anchor by', loc='upper left', title_fontsize=7.8, alignment='left')
    x = np.linspace(-25, 25, 51)
    F = np.array([m.pull(np.array([a, 0.0, 0.0]), np.zeros(3))[0] for a in x]) / 1e3
    ax[1].plot(x, -F, color=BLUE, label='program')
    ax[1].plot(x, 41.18 * x, '--', color=SOFT, lw=1.0, label='41.18 kN/m, printed')
    ax[1].set(xlabel='offset ahead (m)', ylabel='force back (kN)', title='All three lines')
    ax[1].legend(loc='lower right')
    save(f, 'offshore_lines')
    q = m.lines[0]
    print('tension at the hull at rest, 20 m, 40 m (kN):', [round(float(np.linalg.norm(q.hold(np.array([o, 0.0, 0.0]) + q.at)[0])) / 1e3) for o in (0.0, -20.0, -40.0)])


def turbine():
    t = Turbine.from_config('nrel_5mw', 9.80665)
    U = np.concatenate([np.arange(3.0, 11.4, 0.4), [11.4], np.arange(11.6, 25.1, 0.4)])
    P, T, B = [], [], []
    for u in U:
        t.settle(u)
        P.append(t.power() / 1e6)
        T.append(t.thrust / 1e3)
        B.append(np.degrees(t.pitch))
    f, ax = fig(56, 3)
    ax[0].plot(U, P)
    ax[0].set(title='Power (MW)', ylim=(0, 6))
    ax[1].plot(U, np.array(T) + t._rotor['mass'] * t.g * np.sin(t.tilt) / 1e3)
    ax[1].plot(*np.array(THRUST).T, 'o', color=ORANGE, ms=4, mec='white', mew=0.6)
    ax[1].set(title='Force in the shaft (kN)', ylim=(0, 1000))
    ax[2].plot(U, B, label='program')
    ax[2].plot(*np.array(PITCH).T, 'o', color=ORANGE, ms=4, mec='white', mew=0.6, label='report of NREL')
    ax[2].set(title='Pitch of the blades (deg)', ylim=(0, 32))
    ax[2].legend(loc='upper left')
    for a in ax:
        a.set(xlabel='wind at the hub (m/s)', xlim=(3, 25), xticks=[5, 10, 15, 20, 25])
    save(f, 'offshore_turbine')
    k = int(np.argmax(T))
    print(f'largest thrust {T[k]:.0f} kN at {U[k]:.1f} m/s; at 25 m/s {T[-1]:.0f} kN')


def tank():
    """The drilling platform as in the tank: eight level springs of 2750 lb/ft instead of the chains. The report does not say where they are fixed, so here
    they pull near the center of gravity and do not turn the platform."""
    c, k, L = load_config('drilling_semi'), 2750 * 4.4482216 / 0.3048, 1000.0
    lines = []
    for i in range(8):
        d = np.array([np.cos(np.pi * (i + 0.5) / 4), np.sin(np.pi * (i + 0.5) / 4)])
        lines.append({'from': [*(5.0 * d).round(3).tolist(), 2.042], 'anchor': [*((5.0 + L) * d).round(3).tolist(), 2.042]})
    c['mooring'] = {'lines': lines, 'pretension': 3e5, 'pieces': [{'type': 'spring', 'length': 'auto'}],
                    'types': {'spring': {'diameter': 0.05, 'mass': 2.1, 'weight': 0.05, 'stiffness': k * L}}}
    return c


def waves():
    file = KEEP / 'offshore_waves.pkl'
    if not file.is_file():
        T = np.concatenate([np.arange(8.0, 19.0, 1.0), np.arange(19.0, 26.1, 0.5)])
        KEEP.mkdir(parents=True, exist_ok=True)
        file.write_bytes(pickle.dumps(response(tank(), T, height=7.3, cycles=40, deep=True)))
    r = pickle.loads(file.read_bytes())
    f, ax = fig(66, 3)
    for a, k, dots, title, top in ((ax[0], 3, HEAVE, 'Heave (m/m)', 1.6), (ax[1], 1, SURGE, 'Surge (m/m)', 1.6), (ax[2], 5, [(t, x / 0.3048) for t, x in TILT], 'Pitch (deg/m)', 0.8)):
        a.plot(r[:, 0], r[:, k], color=BLUE, label='program')
        a.plot(*np.array(dots).T, 'o', color=ORANGE, ms=4, mec='white', mew=0.6, label='model test, 1971')
        a.set(xlabel='wave period (s)', xlim=(7.5, 26.5), ylim=(0, top), xticks=range(8, 27, 6), title=title)
    ax[1].plot(*np.array(THEIRS).T, 's', color=SOFT, ms=3.4, mec='white', mew=0.5, label='calculation of the report', zorder=1.5)
    f.legend(handles=ax[1].get_legend_handles_labels()[0], loc='outside lower center', ncols=3)
    save(f, 'offshore_waves')
    print('period, surge, heave, pitch:')
    print(np.round(r[:, [0, 1, 3, 5]], 2).tolist())


def rov():
    d = case('mooring_inspection')
    f, ax = fig(66, 2)
    for a, c, q, s in zip(ax, d['clouds'], d['metrics']['inspected_lines'], d['lines']):
        top = s['top']
        across = lambda x: np.interp(x, s['drawing'][0][:, 1] + top[2], s['drawing'][0][:, 0])
        a.plot(np.linalg.norm(c[:, 1:3] - c[:, 4:6], axis=1) - across(c[:, 3]), c[:, 3], '.', color=ORANGE, ms=2.2, label='points of the sonar')
        z = np.linspace(c[:, 3].min(), c[:, 3].max(), 200)
        a.plot(np.interp(z - top[2], s['fit'][0][:, 1], s['fit'][0][:, 0]) - across(z), z, color=BLUE, label='line through them')
        a.axvline(0.0, color=SOFT, lw=1.0, ls='--', label='line in the drawing')
        a.set(xlabel='distance from the drawing (m)', ylim=(68, 12), title=f"Line {q['line']}")
    ax[0].set_ylabel('depth (m)')
    f.legend(handles=ax[0].get_legend_handles_labels()[0], loc='outside lower center', ncols=3)
    save(f, 'offshore_rov')
    print(f"{d['seconds']:.0f} s", d['metrics'])


def usv():
    d = case('turbine_inspection')
    boat, rig = d['vehicles']['usv'], d['vehicles']['turbine']
    p, g = np.asarray(boat['position']), np.asarray(rig['position'])
    q = np.concatenate([x for t, x in d['scans'] if t > 90.0])  # the rotor stands still from here on
    pick = np.random.default_rng(1).permutation(len(q))[:60000]
    f, ax = fig(86, 2)
    ax[0].plot(p[:, 1] - g[:, 1], p[:, 0] - g[:, 0], color=BLUE, lw=1.4)
    ax[0].plot(p[0, 1] - g[0, 1], p[0, 0] - g[0, 0], 'o', color=BLUE, ms=5, mec='white', mew=0.7)
    v = Floater(load_config('oc4_semi'))
    yaw = np.radians(load_config('oc4_semi').get('heading', 0.0))
    for m in v.members:
        if m.load and abs(m.axis[2]) > 0.9:
            ax[0].add_patch(plt.Circle((m.a[1] * np.cos(yaw) + m.a[0] * np.sin(yaw), m.a[0] * np.cos(yaw) - m.a[1] * np.sin(yaw)), 0.5 * float(np.max(m.d)), color='#f2a600', lw=0))
    ax[0].set(aspect='equal', xlabel='east of the turbine (m)', ylabel='north of the turbine (m)', title='Way of the boat')
    ax[1].scatter(q[pick, 1], -q[pick, 2], s=0.35, c=BLUE, lw=0, alpha=0.5, rasterized=True)
    ax[1].set(aspect='equal', xlabel='starboard of the tower (m)', ylabel='above the calm water (m)', title='Points of the lidar', xlim=(-68, 68), ylim=(-6, 158))
    save(f, 'offshore_usv')
    print(f"{d['seconds']:.0f} s", d['metrics'])


if __name__ == '__main__':
    for name in sys.argv[1:] or ['lines', 'turbine', 'waves', 'rov', 'usv']:
        globals()[name]()
