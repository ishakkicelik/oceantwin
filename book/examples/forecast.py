"""The example of the chapter on the digital twin."""
from oceantwin_core.scenario import build_scenario, load_scenario

world, agents, _ = build_scenario(load_scenario('rov_thruster_failure'))
rov = agents['rov']
while rov.sim.t < 100:
    rov.step(agents)
ahead = rov.twin.forecast(rov.state, rov.pilot, horizon=150)
print(rov.twin.diagnosis.faulty)
print(ahead['finished'], ahead['finish_time'], ahead['energy_wh'])
