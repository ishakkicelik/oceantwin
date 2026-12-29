"""Figures and numbers of the chapters on motion and actuators. Run: python make_motion.py"""
from style import *
from oceantwin_core import hydrodynamics as hd
from oceantwin_core.simulator import Simulator
from oceantwin_core.vehicles import load_vehicle

deg = np.degrees


def run(vehicle, command, seconds, dt=0.02, every=5, **start):
    s = Simulator(vehicle, None, dt, **start)
    out = []
    for i in range(int(seconds / dt)):
        s.step(np.asarray(command(s) if callable(command) else command, float))
        if i % every == 0:
            out.append([s.t, *s.position, *s.euler, *s.nu])
    return np.array(out)


# ---- drag curves
f, ax = fig(54, 2)
x = np.linspace(0.02, 4, 300)
ax[0].plot(x, [hd.hoerner_drag(2 * q, 1.0) for q in x], color=BLUE)
for n in ('otter', 'survey_boat', 'supply_vessel'):
    v = load_vehicle(n)
    b = v.cfg['pontoon']['beam'] if n == 'otter' else v.size[1]
    q = b / (2 * v.draft)
    ax[0].plot(q, v.cd, 'o', color=ORANGE, ms=5, mec='white')
    label(ax[0], q + (0.0 if n == 'supply_vessel' else 0.08), v.cd + (-0.12 if n == 'supply_vessel' else 0.09), ha='center' if n == 'supply_vessel' else 'left', text= {'otter': 'Otter, one hull', 'survey_boat': 'survey boat', 'supply_vessel': 'supply vessel'}[n])
    print(n, 'B/2T', q, 'Cd', v.cd, 'draft', v.draft, 'mass', v.mass)
ax[0].set(title='Ship section across the flow', xlabel='beam / (2 draft)', ylabel='drag coefficient', ylim=(0, 2.1), xlim=(0, 4))
Re = np.geomspace(1e3, 1e6, 400)
r = load_vehicle('remus100')
L, D = r.size[:2]
ax[1].semilogx(Re, [hd.cylinder_drag(L, D, q / (D * 1e6), 0.0) for q in Re], color=BLUE)
q = 0.1 * D * 1e6
ax[1].plot(q, hd.cylinder_drag(L, D, 0.1, 0.0), 'o', color=ORANGE, ms=5, mec='white')
label(ax[1], q, hd.cylinder_drag(L, D, 0.1, 0.0) - 0.09, 'side flow of 0.1 m/s', ha='right')
ax[1].set(title='REMUS 100 across the flow', xlabel='Reynolds number', ylim=(0, 1.05))
save(f, 'motion_drag')

# ---- added mass of a spheroid
f, ax = fig(50, 2, gridspec_kw={'width_ratios': [1, 1]})
ab = np.linspace(1.02, 12, 300)
k = np.array([hd.spheroid_added_mass(q, 1.0, 0.0, 1.0) / hd.spheroid_mass(q, 1.0, 1.0)[0] for q in ab])
k6 = np.array([hd.spheroid_added_mass(q, 1.0, 0.0, 1.0)[4] / hd.spheroid_mass(q, 1.0, 1.0)[1][1] for q in ab])
for y, c, t, dy in ((k[:, 0], BLUE, 'forward', 0.05), (k[:, 1], ORANGE, 'sideways', 0.05), (k6, AQUA, 'turning', -0.06)):
    ax[0].plot(ab, y, color=c); label(ax[0], 11.9, y[-1] + dy, t, ha='right')
ax[0].set(title='Added mass / mass of a spheroid', xlabel='length / diameter', ylim=(0, 1.05), xlim=(1, 12))
v = load_vehicle('bluerov2_heavy')
names = ['forward', 'sideways', 'down']
ax[1].barh([2.17, 1.17, 0.17], [v.mass] * 3, height=0.3, color=BLUE, label='own mass')
ax[1].barh([1.83, 0.83, -0.17], np.diag(v.MA)[:3], height=0.3, color=ORANGE, label='added mass')
ax[1].set_yticks([2, 1, 0], names); ax[1].tick_params(axis='y', length=0); ax[1].grid(axis='y', visible=False)
ax[1].set(title='BlueROV2 Heavy (kg)', xlim=(0, 22)); ax[1].legend(loc='upper right')
save(f, 'motion_added_mass')
print('REMUS k1, k2, k6', r.MA[0, 0] / r.mass, r.MA[1, 1] / r.mass, r.MA[4, 4] / r.inertia[1, 1], 'mass', r.mass)

# ---- turning circles
f, ax = fig(66, 2)
for rudder, c in ((5, BLUE), (10, ORANGE), (20, AQUA)):
    s = run(load_vehicle('remus100'), lambda s: [0.0 if s.t < 20 else np.radians(rudder), 0.0, 1200.0], 160, velocity=(1.6, 0, 0, 0, 0, 0), position=(0, 0, 10.0))
    s = s[s[:, 0] > 14]
    a = s[s[:, 0] > 20][0]
    ax[0].plot(s[:, 2] - a[2], s[:, 1] - a[1], color=c, label=f'{rudder}°')
    w = s[-1]; print('REMUS rudder', rudder, 'speed', np.hypot(w[7], w[8]), 'rate deg/s', deg(w[12]), 'radius', np.hypot(w[7], w[8]) / w[12], 'roll', deg(w[4]))
ax[0].set(title='REMUS 100, 1200 rpm', xlabel='east (m)', ylabel='north (m)', aspect='equal'); ax[0].set_xlim(-8, 128); ax[0].legend(title='rudder', loc='upper right', title_fontsize=7.8)
for rudder, c in ((5, BLUE), (10, ORANGE)):
    v = load_vehicle('container_ship')
    s = run(v, lambda s: [0.0 if s.t < 30 else np.radians(rudder), 70.0], 1100, dt=0.05, every=20, velocity=(7.3, 0, 0, 0, 0, 0))
    a = s[s[:, 0] > 30][0]
    ax[1].plot(s[:, 2] - a[2], s[:, 1] - a[1], color=c, label=f'{rudder}°')
    w = s[-1]; print('ship rudder', rudder, 'speed', a[7], np.hypot(w[7], w[8]), 'rate', deg(w[12]), 'radius', np.hypot(w[7], w[8]) / w[12], 'roll', deg(w[4]), 'advance, tactical diameter', s[np.argmax(np.unwrap(s[:, 6]) - s[0, 6] > np.pi / 2), 1] - a[1], s[np.argmax(np.unwrap(s[:, 6]) - s[0, 6] > np.pi), 2] - a[2])
ax[1].set(title='Container ship, 70 rpm', xlabel='east (m)', aspect='equal'); ax[1].set_xlim(-150, 3100); ax[1].legend(title='rudder', loc='upper right', title_fontsize=7.8)
save(f, 'motion_turn')

# ---- roll decay
f, ax = fig(48, 2)
for a, n, c, T in ((ax[0], 'survey_boat', BLUE, 12), (ax[1], 'supply_vessel', BLUE, 60)):
    v = load_vehicle(n)
    s = run(v, np.zeros(v.command.size), T, attitude=(np.radians(10.0), 0, 0))
    a.plot(s[:, 0], deg(s[:, 4]), color=c); a.set(xlabel='time (s)', xlim=(0, T), ylim=(-10, 11))
    print(n, 'GM', v.gm, 'periods heave roll pitch', v.periods, 'mass', v.mass)
ax[0].set(title='Survey boat: roll angle (deg)'); ax[1].set(title='Supply vessel: roll angle (deg)')
save(f, 'motion_decay')

# ---- thrusters
v = load_vehicle('bluerov2_heavy')
f, ax = fig(54, 2)
ax[0].plot(v.curve.pwm, v.curve.force, color=BLUE); ax[0].axhline(0, color=AXIS, lw=0.6)
ax[0].set(title='T200 at 16 V: force (N)', xlabel='pulse width (µs)', xlim=(1100, 1900))
ax[1].plot(v.curve.force, v.curve.power, color=BLUE); ax[1].set(title='Power (W)', xlabel='force (N)', ylim=(0, 400))
save(f, 'actuator_t200')
q = v.curve.pwm_for(np.array([5.0, 20.0, -20.0, 0.5])); print('pwm for 5, 20, -20, 0.5 N', q, v.curve.force_at(q), 'power', v.curve.power_at(q), 'min max', v.curve.min_force, v.curve.max_force, 'dead zone', v.curve.pwm[(v.curve.force == 0)][[0, -1]])
print('largest forward force of the ROV', (v.K_pinv @ np.array([1, 0, 0, 0, 0, 0]))[:4], 'speed for 100 N', np.roots([18.18, 4.03, -100.0]))
s = run(load_vehicle('bluerov2_heavy'), lambda s: s.vehicle.allocate(np.array([60.0, 0, -1.8, 0, 0, 0])), 20, dt=0.01, position=(0, 0, 5.)); print('ROV with 60 N', s[-1, 7:10], 'power', None)

# ---- propeller of the REMUS and the resistance of the ships
f, ax = fig(54, 2)
u = np.linspace(0, 2.6, 100)
for rpm, c in ((900, BLUE), (1200, ORANGE), (1500, AQUA)):
    y = [r.propulsion(rpm, q)[0] for q in u]; ax[0].plot(u, y, color=c); label(ax[0], 0.3, np.interp(0.3, u, y) + 9, f'{rpm} rpm')
ax[0].set(title='REMUS 100: thrust (N)', xlabel='speed (m/s)', ylim=(0, None), xlim=(0, 2.6))
p, su = load_vehicle('survey_boat'), load_vehicle('supply_vessel')
u = np.linspace(0, 7.7, 200)
ax[1].plot(u, [su.surge_resistance(q) / 1e3 for q in u], color=BLUE)
ax[1].set(title='Supply vessel: resistance (kN)', xlabel='speed through the water (m/s)', ylim=(0, None), xlim=(0, 7.7))
save(f, 'actuator_propeller')
print('thrust 1200 rpm at 0, 1.5', r.propulsion(1200, 0.0), r.propulsion(1200, 1.5), 'survey boat resistance at 1, 2, 3', [p.surge_resistance(q) for q in (1., 2., 3.)], 'supply 2.5, 5, 7.7', [su.surge_resistance(q) / 1e3 for q in (2.5, 5., 7.7)])
o = load_vehicle('otter'); print('Otter: resistance at 1.5', o.resistance(1.5), 'shaft speed for it', o.shaft_speed([o.resistance(1.5) / 2] * 2), 'limits', o.n_max, o.n_min, 'periods', 2 * np.pi / np.sqrt(np.diag(o.G)[2:5] / np.diag(o.mass_matrix)[2:5]), 'draft', o.draft)
