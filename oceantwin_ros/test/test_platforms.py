"""Platforms with real ROS messages: mooring lines, tensions, nacelle and blades."""
import xml.etree.ElementTree as ET

import numpy as np
import pytest
import yaml

pytest.importorskip('rclpy')

from rclpy.qos import DurabilityPolicy, QoSProfile  # noqa: E402
from test_node import Bench  # noqa: E402


def test_a_floating_wind_turbine_with_its_lines(tmp_path):
    path = tmp_path / 'platform.yaml'
    path.write_text(yaml.safe_dump({
        'name': 'platform', 'dt': 0.05, 'ocean': {'seabed_depth': 200, 'wind': {'speed': 8, 'direction_from': 0}},
        'vehicles': [{'name': 'rig', 'model': 'oc4_semi', 'heading': 90}]}))
    b = Bench(path)
    try:
        for topic in ('/rig/mooring/lines', '/rig/mooring/tension', '/rig/odom', '/oceantwin/true_poses', '/tf'):
            b.listen(topic)
        b.listen('/rig/robot_description', qos=QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        b.run(3.0)
        tension = b.last('/rig/mooring/tension').data
        assert len(tension) == 3 and all(5e5 < t < 3e6 for t in tension)
        lines, sim = b.last('/rig/mooring/lines'), b.node.vehicles['rig'].agent.sim
        ends = {(round(p.x), round(p.y), round(p.z)) for p in lines.points}
        for line in sim.mooring.points():
            for north, east, down in (line[0], line[-1]):
                assert any(np.hypot(x - east, y - north) < 1.5 and abs(z + down) < 1.5 for x, y, z in ends)
        robot = ET.fromstring(b.last('/rig/robot_description').data)
        assert {x.get('name') for x in robot.iter('link')} == {'rig/base_link', 'rig/nacelle', 'rig/blade_1', 'rig/blade_2', 'rig/blade_3'}
        frames = {t.child_frame_id for m in b.seen['/tf'] for t in m.transforms}
        assert {'rig/base_link', 'rig/nacelle', 'rig/blade_1'} <= frames and not any('line' in f for f in frames)
        poses = {t.child_frame_id: t.transform for t in b.last('/oceantwin/true_poses').transforms}
        hub = sim.position + sim.R @ sim.vehicle.turbine.hub
        at = poses['rig_nacelle'].translation
        assert np.linalg.norm([at.x - hub[1], at.y - hub[0], at.z + hub[2]]) < 1.0
        assert sum(n.startswith('rig_line_') for n in poses) == sum(len(line) - 1 for line in sim.mooring.points())
    finally:
        b.close()
