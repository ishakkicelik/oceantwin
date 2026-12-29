"""Tide, tidal current and climate of the places that come with OceanTwin."""
import csv
from pathlib import Path

import numpy as np
import pytest

from oceantwin_core.coastal import _distances
from oceantwin_core.places import at_place, climate, places, season
from oceantwin_core.scenario import build_scenario
from oceantwin_core.tide import Tide, node_factors, speed

HOURS = 3600.0 * np.arange(48)


@pytest.fixture(scope='module')
def noaa():
    with open(Path(__file__).parent / 'data' / 'noaa_tides.csv', encoding='utf-8') as f:
        rows = list(csv.DictReader(line for line in f if not line.startswith('#')))
    return {k: np.array([float(r[k]) for r in rows]) for k in rows[0]}


@pytest.mark.parametrize('name', ['golden_gate', 'monterey_canyon', 'maui'])
def test_tide_is_that_of_noaa(noaa, name, compare):
    ours = Tide(places()[name]['tide']['constants'], '2026-07-01 00:00')(HOURS)
    assert np.std(noaa[name + '_tide']) > 0.15  # there is a tide to compare
    compare('Tide at the three real places', 'predictions of NOAA', ours - noaa[name + '_tide'], 0.012, 'm')


@pytest.mark.parametrize('name', ['golden_gate', 'maui'])
def test_tidal_current_is_that_of_noaa(noaa, name, compare):
    c = places()[name]['tidal_current']
    ours = Tide(c['constants'], '2026-07-01 00:00', c['mean'])(HOURS)
    compare('Tidal current at two of them', 'predictions of NOAA', 100.0 * ours - noaa[name + '_current'], 1.0, 'cm/s')  # NOAA gives 0.1 to 1 cm/s


def test_speeds_and_factors():
    # Speeds of Schureman (1958), table 2, in degrees per hour
    for name, value in {'M2': 28.9841042, 'S2': 30.0, 'N2': 28.4397295, 'K1': 15.0410686, 'O1': 13.9430356, 'P1': 14.9589314,
                        'K2': 30.0821373, 'MM': 0.5443747, 'MF': 1.0980331, 'M4': 57.9682084}.items():
        assert speed(name) == pytest.approx(value, abs=2e-6)
    # Over the 18.6 years the factors stay in the range that is known for them, and are 1 in the mean
    f = {n: np.array([node_factors(0.0, x)[n][0] for x in range(0, 360, 5)]) for n in ('M2', 'O1', 'K1', 'K2')}
    for n, (low, high) in {'M2': (0.963, 1.038), 'O1': (0.806, 1.183), 'K1': (0.882, 1.113), 'K2': (0.748, 1.317)}.items():
        assert f[n].min() == pytest.approx(low, abs=0.003) and f[n].max() == pytest.approx(high, abs=0.003)
        assert f[n].mean() == pytest.approx(1.0, abs=0.03)


def test_season():
    values = list(range(1, 13))
    assert season(values, '2027-07-15 12:00') == pytest.approx(7.0, abs=0.02)
    assert season(values, 'july') == pytest.approx(7.0, abs=0.02)
    assert 7.0 < season(values, '2027-07-31') < 8.0
    assert 1.0 < season(values, '2027-01-01') < 12.0  # between December and January, not outside of them
    for name in places():
        winter, summer = climate(name, 'january')[0], climate(name, 'july')[0]
        assert winter['waves']['hs'] > 0.3 and winter['waves'] != summer['waves']


def test_entries_of_the_user_go_first():
    usual = at_place({'place': 'golden_gate', 'time': 'july'})
    changed = at_place({'place': 'golden_gate', 'time': 'july', 'ocean': {'waves': {'hs': 4.0}, 'wind': None}, 'world': {'terrain': {'water_level': 0.0}}})
    assert changed['ocean']['waves'] == {**usual['ocean']['waves'], 'hs': 4.0}
    assert changed['ocean']['wind'] is None and changed['ocean']['current'] == usual['ocean']['current']
    assert changed['world']['terrain'] == {**usual['world']['terrain'], 'water_level': 0.0}
    own = at_place({'place': 'golden_gate', 'time': 'july', 'ocean': {'current': {'speed': 0.5, 'direction_to': 90}}})
    assert own['ocean']['current'] == {'speed': 0.5, 'direction_to': 90}


@pytest.mark.parametrize('entry, text', [({'place': 'atlantis', 'time': 'july'}, 'unknown place'), ({'place': 'maui'}, 'needs a time'),
                                         ({'time': 'july'}, 'needs a place'), ({'place': 'maui', 'time': 'soon'}, 'name of a month')])
def test_wrong_entries_are_explained(entry, text):
    with pytest.raises(ValueError, match=text):
        at_place(entry)


def test_tidal_current_turns_in_a_run():
    constants = {'M2': [1.0, 0.0]}
    cfg = {'ocean': {'current': {'tidal': {'time': '2026-07-01 00:00', 'direction_to': 90.0, 'mean': 0.0, 'constants': constants}}},
           'vehicles': [{'name': 'boat', 'model': 'otter', 'start': [0, 0, 0]}]}
    _, agents, _ = build_scenario(cfg)
    ocean = agents['boat'].sim.ocean
    tide = Tide(constants, '2026-07-01 00:00')
    for t in (0.0, 1800.0, 6.2 * 3600.0):
        ocean.current.update(t - ocean.current.time)
        assert ocean.current.surface[1] == pytest.approx(float(tide(t)), abs=0.01)
        assert ocean.current.surface[0] == pytest.approx(0.0, abs=1e-9)


def test_distances_are_exact():
    """The search with doubled steps finds along the axes and the diagonals the same cell as a walk from cell to cell."""
    blocked = np.random.default_rng(1).random((23, 31)) > 0.93
    for step in ((1, 0), (0, 1), (-1, 0), (0, -1), (1, 1), (-1, 1)):
        found = _distances(blocked, np.arctan2(step[1], step[0]), 5.0)
        for i in range(23):
            for j in range(31):
                a, b, k = i, j, 0
                while 0 <= a < 23 and 0 <= b < 31 and not blocked[a, b]:
                    a, b, k = a + step[0], b + step[1], k + 1
                inside = 0 <= a < 23 and 0 <= b < 31
                assert found[i, j] == (pytest.approx(5.0 * k * np.hypot(*step), rel=1e-5) if inside else np.inf)
