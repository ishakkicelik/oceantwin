"""Turning circle, zigzag and the other tests of MSS, and the measured turns of the container ship.

The MSS runs come from tools/make_maneuver_reference.m. The numbers from Son and Nomoto (1981) were read from their figures,
to about 3 m in Fig. 9, 0.3 deg in Fig. 14 and 0.01 in Fig. 10 and 11.
"""
from math import atan2, cos, hypot, pi, radians, sin
from pathlib import Path

import numpy as np
import pytest

from oceantwin_core import load_vehicle, ocean
from oceantwin_core.simulator import Simulator
from test_models_against_matlab import OTTER_OF_MSS

D, SHIP = (dict(np.load(Path(__file__).parent / 'data' / f)) for f in ('maneuvers.npz', 'ships.npz'))
MSS = {'coefficients': 'mss', 'max_rudder_deg': 10.0, 'max_rudder_rate_deg': 5.0, 'rudder_time_constant': 1.0}
SPEED, RPM = 24.15 * 1852 / 3600, 118.64  # of Son and Nomoto


def sail(law, seconds, speed=8.0, rpm=70.0, hold=1, **options):
    """Time, x, y, roll, heading without jumps, speed and rate of the heading, once in a second."""
    ship = load_vehicle('container_ship', stability='linear', windage=None, **options)
    sim = Simulator(ship, dt=0.02, velocity=(speed, 0, 0, 0, 0, 0))
    ship.rpm = rpm
    out, heading, last, command = [], 0.0, 0.0, None
    for k in range(round(seconds * 50) + 1):
        roll, pitch, yaw = sim.euler
        heading, last = heading + (yaw - last + pi) % (2 * pi) - pi, yaw
        if k % 50 == 0:
            rate = (sin(roll) * sim.nu[4] + cos(roll) * sim.nu[5]) / cos(pitch)
            out.append((sim.t, *sim.position[:2], roll, heading, hypot(*sim.nu[:2]), rate))
        if k % hold == 0:
            command = law(sim.t, heading, sim.nu[5])
        sim.step(command)
    return np.array(out).T


class Zigzag:
    """The rules of zigzag.m."""

    def __init__(self, rudder, heading, start, rpm):
        self.size, self.heading, self.start, self.rpm, self.rudder = radians(rudder), radians(heading), start, rpm, 0.0

    def __call__(self, t, psi, r):
        if round(t) == self.start:
            self.rudder = self.size
        elif round(t) > self.start:
            if psi >= self.heading and r > 0:
                self.rudder = -self.size
            elif psi <= -self.heading and r < 0:
                self.rudder = self.size
        return self.rudder, self.rpm


def test_turning_circle_of_mss(compare):
    """exTurnCircle.m: 700 s, the rudder is put over after 100 s."""
    t, x, y, roll, psi, speed, _ = sail(lambda t, psi, r: (-radians(35) * (round(t) >= 100), 80.0), 700, **MSS)
    want = D['turn_states']
    compare('Container ship: track of the turning circle, 700 s', 'container.m of MSS', np.hypot(x - want[3], y - want[4]), 0.5, 'm')
    compare('Container ship: heel in the turning circle', 'container.m of MSS', np.degrees(roll - want[7]), 0.02, 'deg')
    # The numbers that turncircle.m prints, here from its own run with steps of 0.005 s
    ref = D['turn_fine'].T
    for psi_, x_, y_ in ((psi, x, y), (np.radians(ref[6]), ref[4], ref[5])):
        at = [np.interp(radians(a), -psi_, np.arange(701)) for a in (89.5, 179.5)]  # turncircle.m rounds the heading to 1 deg
        numbers = np.interp(at[0], t, x_) - x_[100], -np.interp(at[0], t, y_), -np.interp(at[1], t, y_)
        np.testing.assert_allclose(numbers, (974, 646, 1433), atol=3.0)  # advance, transfer, tactical diameter


def test_zigzag_of_mss(compare):
    """exZigZag.m: rudder 20 deg, heading 10 deg, 600 s."""
    _, x, y, _, psi, _, _ = sail(Zigzag(20, 10, 10, 80.0), 600, **MSS)
    want = D['zigzag_fine'].T
    compare('Container ship: track of the zigzag, 600 s', 'zigzag.m of MSS', np.hypot(x - want[4], y - want[5]), 0.6, 'm')
    compare('Container ship: heading in the zigzag', 'zigzag.m of MSS', np.degrees(psi) - want[6], 0.15, 'deg')


@pytest.mark.parametrize('side', [1, -1])
def test_pull_out_of_mss(compare, side):
    """exPullout.m: the turn must end when the rudder comes back. A ship that goes on turning is not stable on its course."""
    rate = sail(lambda t, psi, r: (side * radians(20) * (round(t) < 600), 80.0), 1200, **MSS)[6]
    want = D['pullout'][(1 - side) // 2]
    # container.m gives the rate about the axis of the ship, the heading turns with r cos(roll)
    compare('Container ship: rate of turn in the pull-out', 'container.m of MSS', np.degrees(rate - want)[[-1]], 0.001, 'deg/s')
    assert abs(rate[590]) > radians(0.5) and abs(rate[-1]) < radians(0.001)


def test_rudder_step_and_simulator_of_mss(compare):
    _, x, y, roll, *_ = sail(lambda t, psi, r: (radians(5), 80.0), 200, **MSS)
    compare('Container ship: track after a rudder step of 5 deg', 'container.m of MSS', np.hypot(x - D['step'][3], y - D['step'][4]), 0.4, 'm')
    # SIMcontainer.m: a course change of 5 deg with its controller, which works every 0.1 s
    law = lambda t, psi, r: (-(psi - radians(5) + 10.0 * r), 70.0)
    _, x, y, _, psi, *_ = sail(law, 600, speed=7.0, hold=5, **MSS)
    want = D['sim_container'].T
    compare('Container ship: track of SIMcontainer.m, 600 s', 'SIMcontainer.m of MSS', np.hypot(x - want[3], y - want[4]), 0.05, 'm')


class StripsOf2025:
    """crossFlowDrag.m of November 2025: 21 strips, and the draft also for the flow from below."""

    def __init__(self, length, draft, rho=1025.0):
        self.x, self.scale = np.linspace(-0.5, 0.5, 21) * length, 0.5 * rho * draft * length / 20.0

    def __call__(self, cd, nu_r):
        side, up = nu_r[1] + self.x * nu_r[5], nu_r[2] + self.x * nu_r[4]
        side, up = -self.scale * cd * side * np.abs(side), -self.scale * cd * up * np.abs(up)
        return np.array([0.0, side.sum(), up.sum(), 0.0, self.x @ up, self.x @ side])


def ship_of_2025():
    """The supply vessel as in osv.m of November 2025: with the current in the plane of the hull and not in that of the water, the
    Coriolis forces of the added mass at nu and not at nu_r, and the old strips."""
    ship = load_vehicle('supply_vessel', windage=None, stability='linear')
    ship.cross_flow, own = StripsOf2025(ship.size[0], ship.draft), ship.acceleration

    def acceleration(t, nu, position, R, sea):
        yaw = atan2(R[1, 0], R[0, 0])
        v = sea.current.mean
        body = np.array([v[0] * cos(yaw) + v[1] * sin(yaw), v[1] * cos(yaw) - v[0] * sin(yaw), 0.0])
        ned, flat = R @ body, ocean.Ocean(rho=ship.rho)
        flat.current.mean, flat.current.vertical = ned[:2], ned[2]
        nr = nu - [*body, 0, 0, 0]
        f = lambda h: np.concatenate([np.cross(nr[3:], h[:3]), np.cross(nr[:3], h[:3]) + np.cross(nr[3:], h[3:])])
        return own(t, nu, position, R, flat) - ship.Minv @ (f(ship.MA @ nu) - f(ship.MA @ nr))
    ship.acceleration = acceleration
    return ship


def replay(name):
    """Our vehicle with the commands of an MSS run."""
    data = SHIP if 'osv' in name else D
    states, u = data[name + '_x'], data[name + '_u']
    if 'otter' in name:
        vehicle = load_vehicle('otter', payload={'mass': 25.0, 'position': [0.19, 0.0, -0.35]}, **OTTER_OF_MSS)
        act = lambda c: vehicle.apply_shaft_speed(c)
        stream = lambda: (0.3, radians(30), 0.0)
    elif 'osv' in name:
        vehicle = ship_of_2025()
        act = lambda c: vehicle.apply(c[:4], c[4:])
        stream = lambda: (0.5, radians(-140), 0.0)
    else:
        vehicle = load_vehicle('remus100')
        top = np.array([vehicle.max_angle, vehicle.max_angle, vehicle.max_rpm])

        def act(c):
            vehicle.actuator = np.clip(c[:3], -top, top)
        stream = lambda: tuple(now[0][3:]) if u.shape[1] > 3 else (0.0, 0.0, 0.0)
    each = (len(u) - 1) // (len(states) - 1)
    now, sea = [u[0]], ocean.Ocean(rho=vehicle.rho)
    vehicle.actuate = lambda step, dt: act(now[0])
    out, x = [], states[0]
    sim = Simulator(vehicle, sea, dt=1.0 / each, position=x[6:9], attitude=x[9:], velocity=x[:6])
    sim._limit_position = lambda: None  # MSS has no surface for the REMUS 100
    for k in range(len(u)):
        if k % each == 0 and k > 0:
            out.append((*sim.position, *sim.euler, *states[k // each][6:]))
        now[0] = u[k]
        speed, direction, sea.current.vertical = stream()
        sea.current.mean = speed * np.array([cos(direction), sin(direction)])
        sim.step()
    out = np.array(out)
    turn = (out[:, 3:6] - out[:, 9:] + pi) % (2 * pi) - pi
    return np.linalg.norm(out[:, :3] - out[:, 6:9], axis=1), np.degrees(turn)


@pytest.mark.parametrize('name, title, source, limit', [
    ('sim_otter_1', 'Otter: heading steps, 1000 s', 'SIMotter.m of MSS', 1e-5),
    ('sim_otter_2', 'Otter: waypoints, 1000 s', 'SIMotter.m of MSS', 1e-5),
    ('sim_osv', 'Supply vessel: dynamic positioning, 250 s', 'SIMosv.m of MSS, November 2025', 1e-6),
    ('sim_remus_1', 'REMUS 100: steps of heading and depth, 1400 s', 'SIMremus100.m of MSS', 1e-4),
    ('sim_remus_3', 'REMUS 100: waypoints, 1400 s', 'SIMremus100.m of MSS', 1e-3),
    ('zigzag_remus', 'REMUS 100: zigzag 20-20, 100 s', 'zigzag6dof.m of MSS', 1e-6)])
def test_simulators_of_mss(compare, name, title, source, limit):
    """The commands that MSS gave to its vehicle go to ours."""
    place, angle = replay(name)
    compare(title, source, place, limit, 'm')
    assert np.max(np.abs(angle)) < 1e-3


@pytest.mark.parametrize('gm, right, top, bottom', [(3.0, 1248, 873, None), (0.5, 1110, 808, -263), (0.3, 957, 731, -236)])
def test_turning_circle_of_the_paper(compare, gm, right, top, bottom):
    """Fig. 9 of Son and Nomoto: 24.15 kn, rudder 15 deg."""
    _, x, y, roll, *_ = sail(lambda t, psi, r: (radians(15), RPM), 290, SPEED, RPM, metacentric_height=gm)
    error = [y.max() - right, x.max() - top] + ([x.min() - bottom] if bottom else [])
    compare('Container ship: size of the turning circle for three GM', 'Fig. 9 of Son and Nomoto (1981)', error, 6.0, 'm')
    if gm == 0.3:
        compare('Container ship: largest heel in the turn', 'Fig. 9 of Son and Nomoto (1981)', np.degrees(roll.min()) + 21.2, 0.5, 'deg')


@pytest.mark.parametrize('gm, peaks', [(3.0, (30.0, -30.0, 29.3, -29.3)), (0.3, (38.5, -33.0, 32.0, -32.0))])
def test_zigzag_of_the_paper(compare, gm, peaks):
    """Fig. 14 of Son and Nomoto: 24.15 kn, zigzag 20-20."""
    *_, roll, psi, _, _ = sail(Zigzag(20, 20, 0, RPM), 310, SPEED, RPM, metacentric_height=gm)
    psi = np.degrees(psi)
    turns = [psi[i] for i in range(1, 310) if (psi[i] - psi[i - 1]) * (psi[i + 1] - psi[i]) < 0 and abs(psi[i]) > 21][:4]
    compare('Container ship: largest headings in the zigzag for two GM', 'Fig. 14 of Son and Nomoto (1981)', np.array(turns) - peaks, 0.8, 'deg')
    if gm == 0.3:
        compare('Container ship: largest heel in the zigzag', 'Fig. 14 of Son and Nomoto (1981)',
                np.degrees([roll.min(), roll.max()]) - [-23.7, 18.7], 0.8, 'deg')


# Turns of a model by Matsumoto, circles in Fig. 10 and 11: rudder in deg, r' = r L / V, and rudder, V / V0
TURNING = [(-35, -0.603), (-25, -0.432), (-15, -0.299), (-10, -0.232), (-5, -0.148), (5, 0.143), (10, 0.211), (15, 0.274), (25, 0.403), (35, 0.537)]
SLOWING = [(-35, 0.563), (-25, 0.663), (-15, 0.783), (-10, 0.846), (-5, 0.921), (5, 0.952), (10, 0.873), (15, 0.800), (25, 0.670)]


def steady_turn(ship, rudder):
    """r', V / V0 and v' after 900 s with a fixed rudder."""
    y = np.array([SPEED, 0.0, 0.0, 0.0, 0.0])
    f = lambda y: np.array([*ship.horizontal(y[0], y[1], y[2], y[3], y[4], rudder, RPM), y[3]])
    for _ in range(1800):
        a = f(y)
        b = f(y + 0.25 * a)
        c = f(y + 0.25 * b)
        y = y + (a + 2 * b + 2 * c + f(y + 0.5 * c)) / 12
    speed = hypot(y[0], y[1])
    return y[2] * 175 / speed, speed / SPEED, y[1] / speed


def test_measured_turns(compare):
    """The GM of the model in the tank is not in the paper. The authors compare it with their curve for 3 m."""
    ship = load_vehicle('container_ship', stability='linear', metacentric_height=3.0)
    ours = {a: steady_turn(ship, radians(a)) for a, _ in TURNING}
    rate = np.array([ours[a][0] - m for a, m in TURNING])
    slow = np.array([ours[a][1] - m for a, m in SLOWING])
    compare("Container ship: rate of turn r' in steady turns to 35 deg of rudder", 'model tests of Matsumoto', rate, 0.045)
    compare('Container ship: speed V/V0 in steady turns', 'model tests of Matsumoto', slow, 0.12)
    assert np.sqrt(np.mean(rate ** 2)) < 0.025
    # Over all turns the numbers of the paper are a little closer to the measurements than those of container.m
    mss = load_vehicle('container_ship', stability='linear', metacentric_height=3.0, **MSS)
    other = np.array([steady_turn(mss, radians(a))[0] - m for a, m in TURNING])
    assert np.mean(rate ** 2) < np.mean(other ** 2)
    drift = [ours[a][2] / ours[a][0] for a in (-15, -10, 10, 15)]
    np.testing.assert_allclose(drift, -0.45, atol=0.03)  # Fig. 11: v' = -0.45 r'
