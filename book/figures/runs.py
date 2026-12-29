"""Runs of the program that several figures and chapters use. Results are kept in a temporary folder. Run: python runs.py name"""
import copy
import os
import pickle
import sys
import tempfile
import time
from pathlib import Path

os.environ.setdefault('OPENBLAS_NUM_THREADS', '1')
sys.dont_write_bytecode = True
HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parents[1] / 'oceantwin_core'))
KEEP = Path(os.environ.get('OCEANTWIN_BOOK_TEMP', tempfile.gettempdir())) / 'runs'

import numpy as np  # noqa: E402
from oceantwin_core.encounters import encounter  # noqa: E402
from oceantwin_core.scenario import load_scenario, run_scenario  # noqa: E402


def dvl(usbl):
    c = load_scenario('rov_inspection')
    c['duration'] = 150
    v = c['vehicles'][0]
    v['sensor_faults'] = [{'sensor': 'dvl', 'type': 'dropout', 'start': 50, 'end': 110}]
    v['sensors'] = {'usbl': {'noise': 0.1, 'rate': 1.0} if usbl else False}
    return c


def otter(guidance=True):
    return {'name': 'crab', 'duration': 160, 'seed': 2, 'ocean': {'seabed_depth': 20, 'current': {'speed': 0.5, 'direction_to': 90, 'profile': 'uniform'}},
            'vehicles': [{'name': 'boat', 'model': 'otter', 'start': [0, -15, 0], 'mission': {'type': 'follow', 'points': [[0, 0, 0], [110, 0, 0], [110, 60, 0]], 'speed': 1.2}}]}


RUNS = {
    'dvl_usbl': lambda: dvl(True), 'dvl_only': lambda: dvl(False), 'crab': otter,
    'school': lambda: load_scenario('swarm_school'), 'search': lambda: load_scenario('swarm_search'), 'failure': lambda: load_scenario('rov_thruster_failure'),
    'auv': lambda: load_scenario('auv_survey'), 'patrol': lambda: load_scenario('usv_harbor_patrol'), 'inspection': lambda: load_scenario('rov_inspection'),
    **{f'imazu_{k:02d}': (lambda k=k: encounter(k, 'survey_boat')) for k in (1, 2, 3, 4, 7, 16)},
}


def run(name):
    """Dictionary with vehicles (arrays), metrics, summary and scans of a run."""
    file = KEEP / f'{name}.pkl'
    if not file.is_file():
        KEEP.mkdir(parents=True, exist_ok=True)
        start = time.perf_counter()
        r = run_scenario(copy.deepcopy(RUNS[name]()))
        out = {'vehicles': r.vehicles, 'summary': r.summary(), 'seconds': time.perf_counter() - start,
               'swarm_error': {s.name: s.error for s in r.swarms}, 'scans': {k: v for k, v in r.scans.items() if v},
               'paths': {n: a.path for n, a in r.agents.items()}, 'lanes': {s.name: s.lanes for s in r.swarms}, 'encounters': r.encounters}
        file.write_bytes(pickle.dumps(out))
    return pickle.loads(file.read_bytes())


if __name__ == '__main__':
    for n in sys.argv[1:]:
        r = run(n)
        print(n, f"{r['seconds']:.0f} s", r['summary'])
