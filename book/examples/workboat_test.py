"""First checks of a new vehicle: weight, stability, top speed, turning circle, a short mission."""
import numpy as np
from oceantwin_core.scenario import run_scenario
from oceantwin_core.simulator import Simulator
from oceantwin_core.vehicles import load_vehicle

boat = load_vehicle('workboat.yaml')
print('mass', boat.mass, 'kg, metacentric height', boat.gm, 'm')
print('periods of heave, roll and pitch', boat.periods)

sim = Simulator(boat, dt=0.02)
for k in range(3000):                      # 60 s ahead, then the drive to 35 degrees
    sim.step([0, 1200, 0.0])
print('top speed', sim.nu[0])
track = []
for k in range(5000):
    sim.step([0, 1200, np.radians(-35)])
    track.append(sim.position[:2].copy())
track = np.array(track[-2500:])
print('diameter of the circle', np.ptp(track[:, 0]), 'speed in the turn', np.hypot(*sim.nu[:2]))

result = run_scenario({
    'name': 'workboat', 'duration': 90, 'seed': 1,
    'ocean': {'seabed_depth': 15, 'waves': {'hs': 0.6, 'tp': 4, 'direction_from': 200}, 'wind': {'speed': 8, 'direction_from': 200}},
    'vehicles': [{'name': 'boat', 'model': 'workboat.yaml', 'start': [0, 0, 0],
                  'mission': {'type': 'follow', 'points': [[80, 0, 0], [140, 90, 0]], 'speed': 3.0}}]})
print(result.metrics['boat'])
