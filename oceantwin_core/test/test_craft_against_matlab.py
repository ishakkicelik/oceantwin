"""The vehicles that came into the Marine Systems Simulator (MSS) in autumn 2026 must give the same numbers as the MATLAB files."""
from pathlib import Path

import numpy as np
import pytest

from oceantwin_core import hydrodynamics as hd
from oceantwin_core import load_vehicle, ocean
from oceantwin_core.autopilot import make_autopilot
from oceantwin_core.frames import euler_from_rotation, quaternion_rate, rotation_from_euler, rotation_from_quaternion, skew, wrap
from oceantwin_core.simulator import Simulator

D = dict(np.load(Path(__file__).parent / 'data' / 'craft.npz'))
UNDER_WATER = {'rov': ('bluerov2', 'BlueROV2', 'blueROV2.m'), 'heavy': ('bluerov2_heavy_fossen', 'BlueROV2 Heavy of Fossen', 'blueROV2Heavy.m'),
               'lauv': ('lauv_marie', 'LAUV Marie', 'lauvMarie.m')}


def relative(a, b):
    return (a - b) / np.maximum(1.0, np.abs(b))


def stream(speed, direction, down):
    sea = ocean.Ocean()
    sea.current.mean, sea.current.vertical = speed * np.array([np.cos(direction), np.sin(direction)]), float(down)
    return sea


def exact(key):
    """The numbers of MSS with all digits, and without what our file adds to them."""
    m, k, D_ = float(D[f'{key}_m']), D[f'{key}_k'], D[f'{key}_D']
    out = {'added_mass': D[f'{key}_MA'], 'center_of_buoyancy': D[f'{key}_CB'] - D[f'{key}_CG']}
    if key == 'lauv':
        return {**out, 'size': D['lauv_size'], 'gyration_radii': k, 'linear_damping': np.diag(D_)}
    return {**out, 'inertia': m * k ** 2, 'buoyancy': 1025.0 * 9.81 * float(D[f'{key}_nabla']), 'linear_damping': D_,
            'quadratic_damping': [0.0, 0.0, 0.0, *(5.0 * np.diag(D_)[3:])]}


def loaded(vehicle, tau, D_=None):
    """The vehicle with the external load of MSS instead of its own actuators."""
    if vehicle.kind == 'rov':
        vehicle.actuate = lambda step, dt: None
        vehicle.tau = np.asarray(tau, float)
    else:
        rest = D_ - np.diag(np.diag(D_))  # couplings of 0.001 in the damping matrix, our class leaves them out
        vehicle._actuator_force = lambda actuator, nu_r: tau - rest @ nu_r
    return vehicle


@pytest.mark.parametrize('key', UNDER_WATER)
def test_under_water(key, compare):
    """200 random states with a random load and a 3-D current."""
    name, title, source = UNDER_WATER[key]
    for k in range(200):
        v, x = loaded(load_vehicle(name, **exact(key)), D[f'{key}_tau'][:, k], D[f'{key}_D']), D[f'{key}_x'][:, k]
        got = v.acceleration(0.0, x[:6], x[6:9], rotation_from_euler(*x[9:]), stream(D[f'{key}_V'][k], D[f'{key}_b'][k], D[f'{key}_w'][k]))
        compare(f'{title}: acceleration at 200 random states', f'{source} of MSS', relative(got, D[f'{key}_dx'][:6, k]), 1e-10, 'relative')


@pytest.mark.parametrize('key', UNDER_WATER)
def test_run_under_water(key, compare):
    """120 s with a constant load in a current of 0.3 m/s."""
    name, title, source = UNDER_WATER[key]
    sim = Simulator(loaded(load_vehicle(name, **exact(key)), D[f'{key}_load'], D[f'{key}_D']), stream(0.3, 0.7, 0.02), 0.02, (0.0, 0.0, 10.0))
    for k in range(6001):
        if k % 500 == 0:
            compare(f'{title}: 120 s with a constant load in a current', f'{source} of MSS', sim.position - D[f'{key}_run'][6:9, k // 50], 1e-6, 'm')
        sim.step()


@pytest.mark.parametrize('key', UNDER_WATER)
def test_files_under_water(key):
    """The rounded numbers in our files."""
    name = UNDER_WATER[key][0]
    ours, theirs = load_vehicle(name), load_vehicle(name, **exact(key))
    np.testing.assert_allclose(ours.MA, theirs.MA, atol=1e-4)
    np.testing.assert_allclose(ours.MRB, theirs.MRB, atol=1.5e-3)
    np.testing.assert_allclose(ours.dl, theirs.dl, atol=1e-4)
    np.testing.assert_allclose(ours.r_b, theirs.r_b, atol=5e-5)
    assert ours.weight == theirs.weight and ours.buoyancy == pytest.approx(theirs.buoyancy, rel=1e-4)


def test_thrusters_of_the_bluerov2():
    """The same matrices as MSS. For the Heavy, MSS has the pitch moments of thrusters 2 and 3 with the wrong sign."""
    np.testing.assert_allclose(load_vehicle('bluerov2').K, D['rov_B'], atol=1e-4)
    B = D['heavy_B'].copy()
    B[4, 1:3] *= -1.0
    assert B[4, 0] == B[4, 1] == -B[4, 2] == -B[4, 3]  # thrusters 1 and 2 push forward at the same height, 3 and 4 push backward
    v = load_vehicle('bluerov2_heavy_fossen')
    np.testing.assert_allclose(v.K * v.polarity, B, atol=3e-4)


def test_assumed_drag_of_the_bluerov2():
    """The data sheet: 9 kgf forward and 7 kgf up and down, and 1.5 m/s forward."""
    v = load_vehicle('bluerov2')
    for wrench, share in ((200.0 * np.eye(6)[0], 9.0), (200.0 * np.eye(6)[2], 7.0)):
        v.forces[:] = 0.0
        for step in range(200):
            v.set_command(v.allocate(wrench))
            v.actuate(step, 0.02)
        assert v.tau @ wrench / 200.0 == pytest.approx(share * 9.80665, rel=0.01)
    assert (v.dl[0] + v.dq[0] * 1.5) * 1.5 == pytest.approx(9.0 * 9.80665, rel=0.005)


def test_speed_of_lauv_marie():
    """The assumed propeller: 2.5 m/s at full speed, as on the page of NTNU."""
    v = load_vehicle('lauv_marie')
    sim = Simulator(v, position=(0.0, 0.0, 20.0), velocity=(2.0, 0.0, 0.0, 0.0, 0.0, 0.0))
    for _ in range(3000):
        sim.step([0.0, 0.0, v.max_rpm])
    assert sim.nu[0] == pytest.approx(2.5, abs=0.02)


def survey_usv(gyro=True, r_g=D['usv_CG']):
    """The boat with the exact tables of MSS and without the entries that our file adds. r_g: from the origin to the center of gravity."""
    v = load_vehicle('survey_usv', hydrodynamics={'added_mass': D['usv_MA'], 'damping': D['usv_D'], 'stiffness': D['usv_G'], 'quadratic_roll': D['usv_D'][3, 3]},
                     center_of_gravity=r_g, depth=None, windage=None, damping_at_speed=None, crossover_speed=1e12, **({} if gyro else {'gyro': None}))
    v.cd = 0.0
    return v


def at_origin(x, r):
    """State of MSS at the center of gravity as our state at the middle of the waterline."""
    nu, eta = x[:6].copy(), x[6:12].copy()
    nu[:3] -= np.cross(nu[3:], r)
    eta[2] += r[0] * eta[4]  # the stiffness is linear in the angles
    return nu, eta


def at_gravity(a, nu, r):
    """Our acceleration as that of the center of gravity."""
    return np.concatenate([a[:3] + np.cross(a[3:], r), a[3:]])


def test_survey_usv(compare):
    """200 random states with a random load, with and without the gyro."""
    r = D['usv_CG']
    for gyro, key in ((True, 'usv_dx'), (False, 'usv_off')):
        v = survey_usv(gyro)
        for k in range(200):
            x, load = D['usv_x'][:, k], D['usv_tau'][:, k].copy()
            nu, eta = at_origin(x, r)
            load[3:] += np.cross(r, load[:3])
            v.tau = load
            sim = Simulator(v, None, 0.02)
            if gyro:
                v.inner = x[12:]
            a, _, _ = sim._rate(0.0, nu, eta[:3], np.array([*_quaternion(eta[3:])]))
            compare('Survey USV: acceleration at 200 random states', 'surveyUSV.m of MSS', relative(at_gravity(a, nu, r), D[key][:6, k]), 1e-10, 'relative')
            if gyro:
                rate = v.inner_rate(nu, a)
                compare('Gyrostabilizer: acceleration of the gimbal at 200 random states', 'surveyUSV.m of MSS', relative(rate, D[key][12:, k]), 1e-10, 'relative')
                np.testing.assert_allclose([v.gyro.wanted, v.gyro.torque], D['usv_torque'][:, k], rtol=1e-10, atol=1e-8)
    assert [v.gm for v in (survey_usv(),)] == pytest.approx([D['usv_gm'][0]])
    np.testing.assert_allclose([getattr(survey_usv().gyro, n) for n in ('K', 'k', 'centering', 'gain')], D['usv_gyro'], rtol=1e-12)


def _quaternion(euler):
    from oceantwin_core.frames import quaternion_from_euler
    return quaternion_from_euler(*euler)


@pytest.mark.parametrize('gyro', [False, True])
def test_roll_of_the_survey_usv(gyro, compare):
    """The boat rolls freely for 20 s from 8 deg. The gimbal leans up to 49 deg.

    MSS ties the stiffness in heave to the center of gravity, and we tie it to the waterline in the middle. With the origin at the
    center of gravity both are the same. With our origin the roll differs by less than 0.006 deg."""
    X = D[f'usv_roll{int(gyro)}']
    for r, limit in ((np.zeros(3), 1e-9), (D['usv_CG'], 1e-4)):
        sim = Simulator(survey_usv(gyro, r), None, 0.005, (0.0, 0.0, 0.0), X[9:12, 0])
        sim.vehicle.actuate = lambda step, dt: None
        sim.vehicle.tau = np.zeros(6)
        for k in range(4001):
            if k % 20 == 0:
                difference = sim.euler[0] - X[9, k // 20]
                if r.any():
                    assert abs(difference) < limit
                else:
                    compare(f'Survey USV: free roll for 20 s {"with" if gyro else "without"} the gyro', 'surveyUSV.m of MSS', difference, limit, 'rad')
            sim.step()
    swing = np.degrees(np.abs(X[9]))
    assert swing[100:].max() < (0.01 if gyro else 0.1)
    if gyro:
        assert 45.0 < np.degrees(np.abs(X[12]).max()) < 60.0


def test_northern_clipper(compare):
    """200 random states. The MATLAB file has no Coriolis forces, so they are taken out of our result."""
    v = load_vehicle('northern_clipper', windage=None, wave_drift=None)
    v.cd = 0.0
    i = np.ix_([0, 1, 5], [0, 1, 5])
    np.testing.assert_allclose((v.MRB + v.MA)[i], D['clip_M'], rtol=1e-6)
    np.testing.assert_allclose(np.diag([v.xu, v.dl[1], v.dl[5]]) + v.coupling[i], D['clip_D'], rtol=1e-5)
    sea = ocean.Ocean()
    low = np.linalg.inv(D['clip_M'])
    for k in range(200):
        x, tau = D['clip_x'][:, k], D['clip_tau'][:, k]
        nu = np.array([x[3], x[4], 0.0, 0.0, 0.0, x[5]])
        v.tau = np.zeros(6)
        v.tau[[0, 1, 5]] = tau
        force = v.mass_matrix @ v.acceleration(0.0, nu, np.array([x[0], x[1], 0.0]), rotation_from_euler(0.0, 0.0, x[2]), sea)
        coriolis = hd.coriolis_force_cg(v.mass, v.inertia, v.r_g, nu, nu[3:]) + hd.coriolis_force(v.MA, nu)
        got = low @ (force + coriolis)[[0, 1, 5]]
        compare('Northern Clipper: surge, sway and yaw at 200 random states', 'northernClipper.m of MSS', relative(got, D['clip_dx'][3:, k]), 1e-5, 'relative')


def test_thrusters_of_the_northern_clipper():
    """The example of SIMnorthernClipper.m."""
    v = load_vehicle('northern_clipper')
    n = np.array([250.0, -100.0, 50.0, 200.0, 160.0, -80.0])
    v.apply(n, np.zeros(0))
    K = np.array([3.2] * 4 + [31.2] * 2)
    x, y = np.array([30, 22, -22, -30, -38.1, -38.1]), np.array([0, 0, 0, 0, 8.0, -8.0])
    f = K * n * np.abs(n)
    np.testing.assert_allclose(v.tau, [f[4:].sum(), f[:4].sum(), 0, 0, 0, x[:4] @ f[:4] - y[4:] @ f[4:]], rtol=1e-12)


def test_skywalker_x8(compare):
    """200 random states with random commands and wind."""
    v = load_vehicle('skywalker_x8')
    for k in range(200):
        x, (elevator, aileron, throttle), wind = D['x8_x'][:, k], D['x8_u'][:, k], D['x8_w'][:, k]
        R = rotation_from_quaternion(x[9:13] / np.linalg.norm(x[9:13]))
        a, faster, air = v.motion(x[:6], R.T @ wind, R, x[13], np.array([elevator - aileron, elevator + aileron, throttle]))
        compare('Skywalker X8: acceleration at 200 random states', 'skywalkerX8.m of MSS', relative(a, D['x8_dx'][:6, k]), 1e-9, 'relative')
        compare('Skywalker X8: acceleration of the propeller at 200 random states', 'skywalkerX8.m of MSS', relative(faster, D['x8_dx'][13, k]), 1e-9, 'relative')
        np.testing.assert_allclose([air[n] for n in ('speed', 'alpha', 'beta', 'thrust', 'torque')], D['x8_air'][:, k], rtol=1e-9, atol=1e-12)


def test_level_flight_of_the_skywalker_x8():
    """The state for straight and level flight at 18 m/s. MSS finds it with a search that stops earlier than ours."""
    roll, pitch, nu, turning, command = load_vehicle('skywalker_x8').trim(18.0)
    state, (elevator, aileron, throttle) = D['x8_trim'][:14], D['x8_trim'][14:]
    np.testing.assert_allclose(nu[:3], state[:3], atol=1e-3)
    np.testing.assert_allclose(turning, state[13], atol=0.05)
    np.testing.assert_allclose(command, [elevator - aileron, elevator + aileron, throttle], atol=1e-4)


def test_flight_of_the_skywalker_x8(compare):
    """The flight of SIMskywalkerX8.m: 90 s along four points in a wind of 4.5 m/s, with its guidance and controllers written here again."""
    v, h = load_vehicle('skywalker_x8', elevons={'max_angle_deg': 25.0}), 0.01
    sea = ocean.Ocean(wind=ocean.Wind(profile=False))
    sea.wind.mean = np.array([-2.0, 4.0])
    X, trim, points = D['x8_state'].T, D['x8_trim'], np.array([[0, 0], [450, 0], [750, 400], [1150, 400]], float)
    roll0, pitch0, _ = euler_from_rotation(rotation_from_quaternion(trim[9:13]))
    v.inner = X[13, :1].copy()
    sim = Simulator(v, sea, h, X[6:9, 0], euler_from_rotation(rotation_from_quaternion(X[9:13, 0])), X[:6, 0])
    leg, course, turn, sums = 0, None, 0.0, np.zeros(3)
    for i in range(9000):
        if i % 50 == 0:
            compare('Skywalker X8: flight of 90 s along four points', 'SIMskywalkerX8.m of MSS', sim.position - X[6:9, i // 50], 1e-5, 'm')
        roll, pitch, _ = sim.euler
        ground = sim.velocity_ned
        chi = np.arctan2(ground[1], ground[0])
        a = points[leg]
        d = points[leg + 1] - a if leg < 3 else points[3] - points[2]
        angle = np.arctan2(d[1], d[0])
        q = sim.position[:2] - a
        along, side = q[0] * np.cos(angle) + q[1] * np.sin(angle), q[1] * np.cos(angle) - q[0] * np.sin(angle)
        leg += int(leg < 3 and np.hypot(*d) - along < 50.0)
        want = angle - np.arctan(side / 85.0)
        course = chi if course is None else course
        e = np.array([wrap(course - chi), sim.position[2] + 100.0, 18.0 - np.linalg.norm(ground - [-2.0, 4.0, 0.0])])
        roll_d = np.clip(roll0 + 1.6 * e[0] + 0.09 * sums[0], *(np.radians(30.0) * np.array([-1, 1])))
        more = np.clip(0.014 * e[1] + 0.055 * ground[2] + 0.0007 * sums[1], *(np.radians(12.0) * np.array([-1, 1])))
        pitch_d = pitch0 + pitch0 * (1.0 / np.cos(np.clip(roll, -np.radians(30.0), np.radians(30.0))) - 1.0) + more
        elevator = trim[14] + 0.5 * (pitch - pitch_d) + 0.1 * sim.nu[4]
        aileron = trim[15] + 0.63 * (roll_d - roll) - 0.055 * sim.nu[3]
        v.command = v.limit([elevator - aileron, elevator + aileron, trim[16] + 0.07 * e[2] + 0.022 * sums[2]])
        v.lag.state = v.command.copy()  # no servos
        w = 0.5 + np.sqrt(0.5)
        course, turn = course + h * turn, turn + h * (w * w * wrap(want - course) - 2.0 * w * turn)
        sums = np.clip(sums + h * e, [-1.5, -60.0, -12.0], [1.5, 60.0, 12.0])
        sim.step()
    assert np.ptp(X[6]) > 1000.0


WRONG_GRAVITY = 9.797536234323028  # m/s^2. eelumeBuild.m gives a latitude in degrees to gravity.m, which needs radians


def test_eelume(compare):
    """100 random states of the robot with nine links, with random torques, thrusts and currents."""
    v = load_vehicle('eelume', gravity=WRONG_GRAVITY)
    middle = v.middle
    for k in range(100):
        x = D['eel_x'][:, k]
        nu, rate, theta = x[:6].copy(), x[6:14], x[21:]
        nu[:3] += np.cross(nu[3:], middle)
        R = rotation_from_quaternion(x[17:21])
        water = R.T @ [D['eel_V'][k] * np.cos(D['eel_b'][k]), D['eel_V'][k] * np.sin(D['eel_b'][k]), D['eel_w'][k]]
        got = v.motion(nu, theta, rate, water, R[2], np.clip(D['eel_u'][:, k], -v.limit, v.limit))
        got[:3] -= np.cross(got[3:6], middle)
        compare('Eelume: accelerations of the base and the joints at 100 random states', 'eelume.m of MSS', relative(got, D['eel_dx'][:14, k]), 1e-9, 'relative')
        turn, place = v.poses(theta)
        np.testing.assert_allclose(x[14:17, None] + R @ (place + middle).T, D['eel_pos'][:, :, k], atol=1e-12)
        B = v.thruster_matrix(theta)
        B[3:6] += np.cross(middle, B[:3].T).T
        np.testing.assert_allclose(B, D['eel_B'][:, :, k], atol=1e-12)
    assert load_vehicle('eelume').g == pytest.approx(9.8218)


def test_run_of_the_eelume(compare):
    """The first 120 s of SIMeelume.m: the robot bends all joints by 45 deg in a current of 0.3 m/s, turns, and becomes straight again.

    The controller comes from our autopilot. The reference and the step of Euler are those of the MATLAB file."""
    v = load_vehicle('eelume', gravity=WRONG_GRAVITY)
    pilot = make_autopilot(v)
    X, h, middle = D['eel_state'].T, 0.005, v.middle
    nu, rate, theta, p, q = np.zeros(6), np.zeros(8), np.zeros(8), np.zeros(3), np.array([1.0, 0.0, 0.0, 0.0])
    place, angles, turned = np.zeros(3), np.zeros(8), q.copy()
    current = 0.3 * np.array([np.cos(np.radians(170.0)), np.sin(np.radians(170.0)), 0.0])
    corner = np.eye(6)  # MSS controls the beginning of the base link, and we the middle
    corner[3:, :3] = skew(-middle)
    for i in range(24001):
        t = i * h
        if i % 200 == 0:
            compare('Eelume: 120 s with a changing shape in a current', 'SIMeelume.m of MSS', p - X[14:17, i // 200], 1e-6, 'm')
            compare('Eelume: joint angles in these 120 s', 'SIMeelume.m of MSS', theta - X[21:, i // 200], 1e-6, 'rad')
        R = rotation_from_quaternion(q)
        e = turned_back(turned, q)
        error = np.concatenate([R.T @ (p - place), e[1:], theta - angles])
        load = np.clip(-pilot.kp * error - pilot.ki * pilot.integral - pilot.kd * np.concatenate([nu, rate]), *(np.repeat([100.0, 80.0], [6, 8]) * np.array([[-1.0], [1.0]])))
        load[:6] = corner @ load[:6]
        actuator = np.clip(pilot.share(load, theta), -v.limit, v.limit)
        ours = nu.copy()
        ours[:3] += np.cross(nu[3:], middle)
        a = v.motion(ours, theta, rate, R.T @ current, R[2], actuator)
        a[:3] -= np.cross(a[3:6], middle)
        pilot.integral = np.clip(pilot.integral + h * error, -pilot.most, pilot.most)
        p, dq = p + h * (R @ nu[:3]), quaternion_rate(q, nu[3:])
        theta, nu, rate, q = theta + h * rate, nu + h * a[:6], rate + h * a[6:], q + h * dq
        q = q / np.sqrt(q @ q)
        # Reference: 45 deg in the joints 1, 3, 5, 7 and a heading of 90 deg in the first 100 s
        first = t < 100.0
        goal = np.radians(45.0) * np.array([1.0, 0.0] * 4) * first
        place, angles = place + h * (np.array([0.0, first, 0.0]) - place) / 30.0, angles + h * (goal - angles) / 30.0
        f = turned_back(np.array([np.sqrt(0.5), 0.0, 0.0, np.sqrt(0.5)]) if first else np.array([1.0, 0.0, 0.0, 0.0]), turned)
        turned = turned - h * quaternion_rate(turned, 2.0 * f[1:]) / 2.0 / 12.0
        turned = turned / np.sqrt(turned @ turned)
    assert np.degrees(np.abs(X[21:]).max()) > 40.0


def turned_back(a, b):
    """The turn from a to b as a quaternion."""
    w, x = a[0], -a[1:]
    return np.array([w * b[0] - x @ b[1:], *(w * b[1:] + b[0] * x + np.cross(x, b[1:]))])
