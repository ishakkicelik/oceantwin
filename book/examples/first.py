"""The scenario first.yaml with three winds."""
import numpy as np
from oceantwin_core.scenario import load_scenario, run_scenario

for wind in (4, 8, 12):
    cfg = load_scenario('first.yaml')
    cfg['ocean']['wind']['speed'] = wind
    result = run_scenario(cfg)
    boat, m = result.vehicles['boat'], result.metrics['boat']
    roll = np.degrees(boat['euler'][:, 0])
    hs = 4 * np.sqrt(np.sum(result.agents["boat"].sim.ocean.waves.a ** 2) / 2)
    print(wind, round(hs, 2), m['finish_time_s'], m['path_error_rms_m'], roll.std())
