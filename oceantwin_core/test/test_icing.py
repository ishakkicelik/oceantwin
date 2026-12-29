"""Ice from spray and cold air: the growth against measured cases, the load, and what it does to a ship."""
import csv
import json
import warnings
from pathlib import Path

import numpy as np
import pytest

from oceantwin_core.agent import Agent
from oceantwin_core.icing import ABAFT, DECK, DOWNWIND, PPR, RATES, WALL, Icing, icing_rate
from oceantwin_core.instruments import ATMOSPHERE
from oceantwin_core.ocean import Ocean
from oceantwin_core.scenario import run_scenario
from oceantwin_core.simulator import Simulator
from oceantwin_core.vehicles import load_vehicle
from oceantwin_core.view import replay_of

STORM = {'waves': {'hs': 4.0, 'tp': 9.0, 'direction_from': 0}, 'wind': {'speed': 15, 'direction_from': 0}, 'temperature': 2.0, 'air_temperature': -8.0}


def cold_sea(rho):
    """Calm water below air of -10 deg C."""
    sea = Ocean(rho=rho)
    sea.air_temperature = -10.0
    return sea


@pytest.fixture(scope='module')
def cases():
    """The predicted and the measured rates of the 85 cases in cm/h, their types and lengths."""
    with open(Path(__file__).parent / 'data' / 'spray_ice_cases.csv', encoding='utf-8') as f:
        rows = [r for r in csv.reader(f) if not r[0].startswith('#')]
    kind = np.array([r[12] for r in rows])
    x = np.array([[float(v) for v in r[:12]] for r in rows])
    # As in the report: the higher of the two winds, the air of the weather service, the mean of both rates. A third for the type s
    measured = 0.5 * (x[:, 10] + x[:, 11]) / np.where(np.char.startswith(kind, 's'), 3.0, 1.0)
    return icing_rate(np.maximum(x[:, 7], x[:, 8]), x[:, 5], x[:, 6]), measured, kind, x[:, 1]


def level(rate):
    """Light, moderate and heavy icing of the table."""
    return (rate >= 0.7).astype(int) + (rate > 2.0)


def test_the_table():
    """The limits of the table of Overland (1990), and an example by hand."""
    for ppr, rate in zip(PPR, RATES):
        assert icing_rate(10.0, -1.8 - 0.1 * ppr, -1.8) == pytest.approx(rate)
    # 15 m/s, air -8, sea 2: 15 x 6.2 / (1 + 0.3 x 3.8) = 43.458, between 22.4 and 53.3
    assert icing_rate(15.0, -8.0, 2.0) == pytest.approx(0.7 + 1.3 * (43.4579 - 22.4) / 30.9, rel=1e-4)
    assert icing_rate(40.0, -30.0, -1.8) == 4.0 and icing_rate(20.0, 1.0, 2.0) == 0.0 and icing_rate(20.0, -20.0, 7.5) == 0.0


def test_measured_cases(cases, compare):
    """The 58 cases in the open ocean with the wind from ahead or from the side, on ships of 12 to 115 m."""
    rate, measured, kind, length = cases
    sea = np.isin(kind, ['o', 'ol', 'so'])
    assert len(kind) == 85 and sea.sum() == 58 and np.char.startswith(kind, 'd').sum() == 15  # as the authors count them
    assert np.mean(measured[sea] > 2.0) == pytest.approx(0.30, abs=0.015)  # their 30 percent
    compare('Ice from spray, mean rate of 58 cases', 'cases at sea (NOAA)', abs(rate[sea].sum() / measured[sea].sum() - 1.0) * 100.0, 15.0, '%')
    compare('Ice from spray, cases in another class', 'cases at sea (NOAA)', np.mean(level(rate[sea]) != level(measured[sea])) * 100.0, 30.0, '%')
    assert np.corrcoef(rate[sea], measured[sea])[0, 1] > 0.65


def test_wind_from_behind(cases):
    """The factor for a course away from the wind is the one of the 15 cases."""
    rate, measured, kind, _ = cases
    behind = np.char.startswith(kind, 'd')
    assert measured[behind].sum() / rate[behind].sum() == pytest.approx(DOWNWIND, abs=0.01)
    v, sea = load_vehicle('artemis'), Ocean.from_config(STORM, 1)
    ice = Icing(v, sea)
    turned = [ice.rate((0.0, 0.0, 0.0), np.array([[np.cos(a), -np.sin(a), 0], [np.sin(a), np.cos(a), 0], [0, 0, 1.0]])) for a in np.radians([0, 90, 119, 121, 180])]
    assert turned[0] == pytest.approx(float(icing_rate(15.0, -8.0, 2.0, -1.92)), rel=0.01) and ABAFT == pytest.approx(-0.5)
    assert turned == pytest.approx([turned[0]] * 3 + [DOWNWIND * turned[0]] * 2)


def test_load_on_a_trawler():
    """Soviet trawlers of 400 t: 10.6 t of ice with the allowance of the rules, and at most about 16 t in an hour (Lozowski, EOLSS).

    The areas are not printed. For any share between decks and walls the model needs 3.2 to 5.1 cm/h for 16 t/h, near the limit of extreme icing."""
    for walls in (0.0, 1.0, 2.0):  # area of both sides over that of the decks
        deck = 10600.0 / (30.0 + 7.5 * walls)
        assert 3.0 < 16000.0 / (deck * (DECK + WALL * walls) / 100.0) < 5.2


def test_allowance_by_hand():
    """The load of the rules on the survey boat: areas of its file times 30 and 7.5 kg/m^2."""
    v = load_vehicle('survey_boat')
    (h1, a1, x1, _), = v.cfg['icing_surfaces']['above']
    (h2, a2, x2, _), = v.cfg['icing_surfaces']['side']
    ice = Icing(v, Ocean(), {'allowance': 0.5})
    m1, m2 = 15.0 * a1, 7.5 * a2 * 1.05
    assert ice.mass == pytest.approx(m1 + m2)
    assert ice.place[2] == pytest.approx(-(m1 * h1 + m2 / 1.05 * 1.10 * h2) / (m1 + m2)) and ice.place[0] == pytest.approx((m1 * x1 + m2 * x2) / (m1 + m2))
    assert not ice.grows


@pytest.mark.parametrize('name', ['artemis', 'supply_vessel', 'northern_clipper', 'container_ship', 'otter'])
def test_ship_with_ice_floats_at_rest(name):
    """The ship begins at the draft and the trim that carry its ice, and stays there. The moment that belongs to a heel of 1 deg with the
    new stability holds the ship there, as well as the ship without ice with its own moment."""
    v, one, heel = load_vehicle(name), np.radians(1.0), []
    for thickness in (0.0, 1.0):
        sim = Simulator(v, cold_sea(v.rho), 0.04, attitude=(one, 0.0, 0.0), icing={'thickness': thickness})
        ice, deeper, trim = sim.icing, sim.position[2], sim.euler[1]
        sim.pulls['push'] = np.array([0.0, 0.0, 0.0, (v.mass + ice.mass) * v.g * ice.gm * np.sin(one), 0.0, 0.0])
        heel.append([])
        for _ in range(500):
            sim.step()
            heel[-1].append(sim.euler[0])
        assert sim.position[2] == pytest.approx(deeper, rel=0.02, abs=1e-5) and sim.euler[1] == pytest.approx(trim, abs=np.radians(0.05))
    area = v.G[2, 2] / (v.rho * v.g) if hasattr(v, 'G') else v.mass_matrix[2, 2] * v.w3 ** 2 / (v.rho * v.g)
    assert deeper * area * v.rho == pytest.approx(ice.mass, rel=0.05)  # Archimedes. The rest is the trim
    assert np.array(heel[1]) == pytest.approx(np.array(heel[0]), abs=0.03 * one)
    if name != 'container_ship':  # its propeller cannot stand still and turns the ship
        assert np.array(heel[1]) == pytest.approx(one, rel=0.03)


def heel_and_period(name, icing, heel=0.02):
    v = load_vehicle(name)
    sim = Simulator(v, cold_sea(v.rho), 0.04, attitude=(heel, 0.0, 0.0), icing=icing)
    roll = []
    for _ in range(int(60 / 0.04)):
        sim.step()
        roll.append(sim.euler[0])
    roll = np.array(roll)
    down = np.flatnonzero((roll[:-1] > 0) & (roll[1:] <= 0))
    return 0.04 * (down[1] - down[0]), sim


def test_roll_gets_slower(compare):
    """The free roll of the yacht with 60 t of ice against the period from its stiffness and its mass with ice."""
    before, plain = heel_and_period('artemis', None)
    after, sim = heel_and_period('artemis', {'thickness': 6.4})
    v, ice = sim.vehicle, sim.icing

    def period(more, gm, mass):
        """Largest root of the roll coupled with sway and yaw, without damping."""
        M, K = (v.mass_matrix + more)[np.ix_([1, 3, 5], [1, 3, 5])], np.zeros((3, 3))
        K[1, 1] = mass * v.g * gm
        w2 = np.linalg.eigvals(np.linalg.solve(M, K)).real.max()
        return 2.0 * np.pi / np.sqrt(w2)

    want = period(ice.matrix, ice.gm, v.mass + ice.mass) / period(np.zeros((6, 6)), v.gm, v.mass)
    assert ice.gm < v.gm and after > before * 1.05
    compare('Roll period of a ship with ice, share of that without', 'mass and stability', abs(after / before / want - 1.0) * 100.0, 1.5, '%')


def test_ice_grows_in_the_storm():
    v = load_vehicle('artemis')
    sim = Simulator(v, Ocean.from_config(STORM, 1), 0.04)
    for _ in range(int(20 / 0.04)):
        sim.step()
    assert sim.icing.thickness == pytest.approx(sim.icing.speed * 20.0 / 3600.0, rel=0.06) and sim.icing.mass > 0.0
    grown = sim.icing.mass
    sim.reset()
    assert sim.icing.mass == 0.0 < grown
    hours = Simulator(v, Ocean.from_config(STORM, 1), 0.04, icing={'hours': 3})
    assert hours.icing.thickness == pytest.approx(3.0 * sim.icing.rate((0, 0, 0), np.eye(3)))


@pytest.mark.parametrize('change', [{'air_temperature': 0.0}, {'temperature': 9.0}, {'waves': {'hs': 1.5, 'tp': 7.0}}, {'waves': None}, {'wind': None},
                                    {'ice': {'areas': [[[-500, -500], [500, -500], [500, 500], [-500, 500]]], 'thickness': 0.5, 'broken': True}}])
def test_no_ice_without_cold_air_spray_or_wind(change):
    """No ice on a ship in warm air, on a warm sea, in low waves, without wind and between floes."""
    sea = {k: x for k, x in {**STORM, **change}.items() if x is not None}
    sim = Simulator(load_vehicle('artemis'), Ocean.from_config(sea, 1), 0.04)
    for _ in range(3):
        sim.step()
    assert sim.icing is None or sim.icing.mass == 0.0
    with pytest.raises(ValueError, match='no ice forms here|only in cold air'):
        Simulator(load_vehicle('artemis'), Ocean.from_config(sea, 1), 0.04, icing={'hours': 2})


def test_ships_outside_the_measurements():
    """Small boats have no rate, and a large ship gives a warning."""
    assert Simulator(load_vehicle('otter'), Ocean.from_config(STORM, 1), 0.02).icing is None
    with pytest.raises(ValueError, match='15 to 150 m'):
        Simulator(load_vehicle('otter'), Ocean.from_config(STORM, 1), 0.02, icing={'hours': 2})
    high = {**STORM, 'waves': {'hs': 6.0, 'tp': 11.0}}
    with pytest.warns(UserWarning, match='rough estimate'):
        Simulator(load_vehicle('nivalis'), Ocean.from_config(high, 1), 0.04, icing={'hours': 2})
    with warnings.catch_warnings():
        warnings.simplefilter('error')
        Simulator(load_vehicle('nivalis'), Ocean.from_config(high, 1), 0.04, icing={'allowance': 1})


@pytest.mark.parametrize('entry, words', [({'hour': 3}, 'hours'), ({'hours': 1, 'thickness': 2}, 'only one'), ({'thickness': -1}, 'negative'), ({'thickness': '3cm'}, 'number'), (6, 'hours: 6')])
def test_wrong_entries(entry, words):
    with pytest.raises(ValueError, match=words):
        Agent({'model': 'artemis', 'icing': entry}, STORM)


def test_only_ships():
    with pytest.raises(ValueError, match='only a ship'):
        Agent({'model': 'bluerov2', 'icing': {'thickness': 1}}, STORM)


@pytest.mark.parametrize('sea', [{}, {'temperature': 2.0}, {'temperature': 2.0, 'air_temperature': 5.0}, {'temperature': 2.0, 'air_temperature': -1.0}])
def test_only_in_cold_air(sea):
    """Without air below the freezing point there is no ice from spray, whatever the scenario asks for, and a usual scenario has no trace of it."""
    warm = {**STORM, 'air_temperature': None, **sea}
    for entry in ({'hours': 6}, {'thickness': 3}, {'allowance': 1.0}):
        with pytest.raises(ValueError, match='only in cold air'):
            Agent({'model': 'artemis', 'icing': entry}, warm)
    result = run_scenario({'duration': 2, 'dt': 0.04, 'ocean': warm, 'vehicles': [{'name': 'yacht', 'model': 'artemis'}]})
    m, sim = result.summary()['vehicles']['yacht'], result.agents['yacht'].sim
    assert sim.icing is None and not [k for k in m if 'ice' in k] and 'icing' not in replay_of(result)['vehicles'][0]
    assert 'air_temperature' in sea or sim.ocean.air_density() == 1.224


def test_cold_air_is_heavier(compare):
    """Density of dry air at one atmosphere: 1.2250 kg/m^3 at 15 and 1.3943 at -20 deg C (standard atmosphere of ISO 2533 and the gas law)."""
    warm, cold, usual = (Ocean.from_config({'wind': {'speed': 10}, **a}) for a in ({'air_temperature': 15}, {'air_temperature': -20}, {}))
    assert warm.air_density() == pytest.approx(1.2250, abs=1e-4) and cold.air_density() == pytest.approx(1.3943, abs=1e-4) and usual.air_density() == 1.224
    v = load_vehicle('nivalis')
    push = [v.wind_force(np.zeros(6), np.eye(3), o) for o in (usual, cold)]
    assert push[1][0] / push[0][0] == pytest.approx(1.3943 / 1.224, rel=1e-4)
    with pytest.raises(ValueError, match='deg C'):
        Ocean.from_config({'air_temperature': 253})


def test_barometer_and_drone_in_cold_air():
    """The pressure falls faster with the height, and a drone needs slower rotors."""
    drones = [Agent({'model': 'x500', 'start': [0, 0, -100], 'sensors': {'barometer': {'noise': 0.0}}}, sea) for sea in ({}, {'air_temperature': -20})]
    assert drones[1].sim.vehicle.hover / drones[0].sim.vehicle.hover == pytest.approx(np.sqrt(1.225 / 1.3943), rel=1e-3)
    assert ATMOSPHERE - 1.3943 * 9.81 * 100.0 == pytest.approx(99957.0, abs=1.0)


def test_ice_in_the_records(tmp_path):
    """The mass of the ice, the stability and the thickness are in the results."""
    result = run_scenario({'duration': 2, 'dt': 0.04, 'ocean': STORM, 'vehicles': [{'name': 'yacht', 'model': 'artemis', 'icing': {'hours': 5}}]})
    result.save(tmp_path)
    m = json.loads((tmp_path / 'metrics.json').read_text(encoding='utf-8'))['vehicles']['yacht']
    assert m['spray_ice_cm'] == pytest.approx(5 * 1.6, rel=0.1) and m['spray_ice_kg'] > 5e4
    assert 0.0 < m['metacentric_height_with_ice_m'] < result.agents['yacht'].sim.vehicle.gm
    assert 'spray_ice_kg' in (tmp_path / 'yacht.csv').read_text(encoding='utf-8').splitlines()[0]


def test_ice_in_the_viewer():
    """The page gets the thickness and the mass at the start and at the end. The picture shows no ice above the height of the spray."""
    cfg = {'duration': 60, 'dt': 0.04, 'ocean': STORM, 'vehicles': [{'name': n, 'model': 'artemis', 'start': [0, 200 * k, 0], 'icing': e}
                                                                     for k, (n, e) in enumerate({'grows': {'hours': 5}, 'rules': {'allowance': 1.0}, 'none': False}.items())]}
    grows, rules, none = replay_of(run_scenario(cfg))['vehicles']
    assert grows['icing']['cm'][1] > grows['icing']['cm'][0] > 0.0 and grows['icing']['t'][1] > grows['icing']['t'][0] and grows['icing']['top'] == 15.0
    assert rules['icing']['cm'] == pytest.approx([3.38, 3.38], abs=0.01) and rules['icing']['t'][0] == pytest.approx(20.8, abs=0.1)
    assert 'icing' not in none
