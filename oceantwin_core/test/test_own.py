"""Sensors and controllers that the user writes."""
from pathlib import Path

import numpy as np
import pytest

from oceantwin_core.scenario import load_scenario, run_scenario

EXAMPLE = Path(__file__).resolve().parents[2] / 'examples' / 'own_code.yaml'


def test_example():
    r = run_scenario(str(EXAMPLE), duration=40)
    yaw = np.degrees(r.vehicles['boat']['euler'][-100:, 2])
    assert abs(yaw.mean() - 45.0) < 6.0
    t = r.own['boat', 'thermometer']
    assert len(t) == pytest.approx(80, abs=2)
    assert np.mean([m['temperature'] for m in t]) == pytest.approx(21.0, abs=0.05)


def changed(**changes):
    cfg = load_scenario(str(EXAMPLE))
    cfg['vehicles'][0].update(changes)
    return cfg


def test_same_seed_same_measurements():
    a, b = (run_scenario(str(EXAMPLE), duration=5).own['boat', 'thermometer'] for _ in range(2))
    assert a == b


def test_mistakes_are_explained(tmp_path):
    bad = tmp_path / 'bad.py'
    bad.write_text('class One:\n    def __init__(self, vehicle): pass\n    def update(self, state, dt, m): return [1.0]\n'
                   'class Text:\n    def measure(self, sim, rng, others): return 5\n', encoding='utf-8')
    with pytest.raises(ValueError, match='must return 2 finite numbers'):
        run_scenario(changed(controller={'code': f'{bad}:One'}), duration=1)
    with pytest.raises(TypeError, match='must return a dictionary'):
        run_scenario(changed(sensors={'x': {'code': f'{bad}:Text'}}), duration=1)
    with pytest.raises(ValueError, match="no class 'Two'"):
        run_scenario(changed(controller={'code': f'{bad}:Two'}), duration=1)
    with pytest.raises(FileNotFoundError):
        run_scenario(changed(controller={'code': 'missing.py:One'}), duration=1)
    with pytest.raises(ValueError, match='unknown sensors'):
        run_scenario(changed(sensors={'thermo': {'rate': 1}}), duration=1)


def test_faults_of_an_own_sensor():
    cfg = changed(sensor_faults=[{'sensor': 'thermometer', 'type': 'dropout', 'start': 2.0, 'end': 4.0}])
    times = np.array([m['time'] for m in run_scenario(cfg, duration=6).own['boat', 'thermometer']])
    assert not np.any((times >= 2.0) & (times < 4.0)) and np.any(times > 4.0)
