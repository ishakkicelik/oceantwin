"""The node with real ROS messages: topics, axes, commands, services, and the program itself."""
import os
import signal
import subprocess
import sys
import threading
import time
from math import pi

import numpy as np
import pytest
import yaml

rclpy = pytest.importorskip('rclpy')

from geometry_msgs.msg import PoseStamped, Twist  # noqa: E402
from nav_msgs.msg import Path  # noqa: E402
from rclpy.executors import SingleThreadedExecutor  # noqa: E402
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data  # noqa: E402
from rosgraph_msgs.msg import Clock  # noqa: E402
from rosidl_runtime_py.utilities import get_message  # noqa: E402
from std_srvs.srv import SetBool, Trigger  # noqa: E402

from oceantwin_core.frames import euler_from_rotation, rotation_from_euler  # noqa: E402
from oceantwin_msgs.msg import ActuatorCommand, Course  # noqa: E402
from oceantwin_msgs.srv import SetActuatorFault  # noqa: E402
from oceantwin_ros import convert  # noqa: E402

os.environ.setdefault('ROS_AUTOMATIC_DISCOVERY_RANGE', 'LOCALHOST')

SCENARIO = {
    'name': 'ros_test', 'seed': 1,
    'ocean': {'seabed_depth': 20.0, 'current': {'speed': 0.3, 'direction_to': 90}, 'wind': {'speed': 5, 'direction_from': 0},
              'water': {'depth': [0, 20], 'temperature': [20, 12], 'salinity': [36, 38]}},
    'world': {'structures': [{'type': 'pipeline', 'points': [[-40, 8], [60, 8]]}]},
    'objects': [{'name': 'sample', 'type': 'box', 'size': [0.10, 0.04, 0.04], 'mass': 0.3, 'at': [5, 5]}],
    'vehicles': [
        {'name': 'rov', 'model': 'bluerov2_heavy', 'start': [0, 0, 5], 'gripper': {'time': 0.1}, 'navigation': 'sensors', 'twin': True, 'tether': {'to': 'boat', 'length': 150},
         'sensors': {'usbl': True, 'battery': True, 'imaging_sonar': {'beams': 32, 'cells': 50, 'rate': 5}}},
        {'name': 'auv', 'model': 'remus100', 'start': [-20, 0, 12], 'initial_speed': 1.5, 'mission': {'type': 'heading', 'heading': 0, 'depth': 12},
         'sensors': {'ctd': True, 'adcp': True, 'transmissometer': True, 'hydrophone': True, 'altimeter': True, 'multibeam': True, 'sidescan': {'cells': 100},
                     'magnetometer': {'place': [36.8, 28.2]}, 'lbl': {'transponders': [[0, 40, 19], [40, -40, 19]], 'dropout': 0.0}}},
        {'name': 'boat', 'model': 'otter', 'start': [0, 30, 0], 'heading': 90,
         'sensors': {'gnss': True, 'anemometer': True, 'ais': True, 'radar': True, 'lidar': True, 'sonar': True}},
        {'name': 'eel', 'model': 'eelume', 'start': [60, -60, 8], 'mission': {'type': 'hold'}},
        {'name': 'drone', 'model': 'x500', 'start': [60, 60, -10], 'mission': {'type': 'hold'}}],
    'teams': [{'name': 'pair', 'members': ['boat', 'drone']}]}
TOPICS = {  # what every program that uses the package relies on
    'rov': ['odom', 'ground_truth/odom', 'actuator_states', 'status', 'imu/data', 'pressure', 'dvl', 'dvl/twist', 'usbl/pose', 'battery', 'twin', 'tether', 'tether/tension',
            'imaging_sonar', 'imaging_sonar/image', 'gripper/width', 'gripper/load', 'gripper/holds'],
    'auv': ['odom', 'ground_truth/odom', 'imu/data', 'ctd', 'adcp', 'water_clarity', 'sound_levels', 'altimeter', 'multibeam/points', 'sidescan', 'sidescan/image',
            'imu/mag', 'lbl'],
    'boat': ['odom', 'imu/data', 'gnss/fix', 'gnss/velocity', 'gnss/pose', 'wind', 'ais', 'radar/points', 'radar/scan', 'lidar/points', 'sonar/points', 'sonar/scan'],
    'eel': ['odom', 'joint_states', 'pressure'], 'drone': ['odom', 'air_pressure', 'gnss/fix']}


class Bench:
    """The node of the simulator, stepped by hand, and a second node that listens and gives commands."""

    def __init__(self, scenario):
        from oceantwin_ros.simulator import SimulatorNode
        rclpy.init(args=['--ros-args', '-p', f'scenario:={scenario}', '-p', 'real_time_factor:=0.0'])
        self.node, self.user, self.seen = SimulatorNode(), rclpy.create_node('user'), {}
        self.executor = SingleThreadedExecutor()
        self.executor.add_node(self.node)
        self.executor.add_node(self.user)
        self.thread = threading.Thread(target=self._spin, daemon=True)
        self.alive = True
        self.thread.start()

    def _spin(self):
        while self.alive:
            self.executor.spin_once(timeout_sec=0.05)

    def listen(self, topic, kind=None, qos=qos_profile_sensor_data):
        if topic in self.seen:
            return
        if kind is None:
            kind = self.wait(lambda: dict(self.user.get_topic_names_and_types()).get(topic))
            kind = get_message(kind[0])
        self.seen[topic] = []
        self.user.create_subscription(kind, topic, self.seen[topic].append, qos)

    @staticmethod
    def wait(what, seconds=20.0):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            value = what()
            if value:
                return value
            time.sleep(0.02)
        raise AssertionError('nothing came in time')

    def run(self, seconds, until=None):
        """Simulated seconds."""
        for _ in range(round(seconds / self.node.dt)):
            self.node.step()
            if until is not None and until():
                return
        time.sleep(0.1)

    def last(self, topic):
        return self.wait(lambda: self.seen[topic])[-1]

    def call(self, kind, name, request):
        client = self.user.create_client(kind, name)
        assert client.wait_for_service(10.0)
        future = client.call_async(request)
        self.wait(future.done)
        return future.result()

    def close(self):
        self.alive = False
        self.thread.join(3.0)
        self.node.destroy_node()
        self.user.destroy_node()
        rclpy.shutdown()


@pytest.fixture(scope='module')
def scenario(tmp_path_factory):
    path = tmp_path_factory.mktemp('ros') / 'ros_test.yaml'
    path.write_text(yaml.safe_dump(SCENARIO))
    return path


@pytest.fixture(scope='module')
def bench(scenario):
    b = Bench(scenario)
    yield b
    b.close()


# ---------------------------------------------------------------- axes

def test_axes_go_there_and_back():
    p = convert.point([1.0, 2.0, 3.0])  # north, east, down
    assert (p.x, p.y, p.z) == (2.0, 1.0, -3.0)
    np.testing.assert_allclose(convert.ned(p), [1.0, 2.0, 3.0])
    v = convert.body_vector([1.0, 2.0, 3.0])  # forward, starboard, down
    assert (v.x, v.y, v.z) == (1.0, -2.0, -3.0)
    for yaw in np.radians([-170.0, -45.0, 0.0, 30.0, 90.0]):
        assert convert.heading(convert.attitude([0.05, -0.1, yaw])) == pytest.approx(yaw, abs=1e-9)
    north, east = convert.attitude([0.0, 0.0, 0.0]), convert.attitude([0.0, 0.0, pi / 2])
    assert (north.z, north.w) == pytest.approx((np.sqrt(0.5), np.sqrt(0.5)))  # ROS counts from east, counterclockwise
    assert (east.z, abs(east.w)) == pytest.approx((0.0, 1.0), abs=1e-9)
    R = rotation_from_euler(0.2, -0.3, 1.0)
    np.testing.assert_allclose(euler_from_rotation(R), [0.2, -0.3, 1.0], atol=1e-9)
    assert convert.stamp(1.9999999999).sec == 2


# ---------------------------------------------------------------- topics

@pytest.fixture(scope='module')
def heard(bench):
    """All topics of TOPICS for 11 s, because the slowest sensor comes every 5 s."""
    names = [f'/{v}/{t}' for v, topics in TOPICS.items() for t in topics]
    for name in names:
        bench.listen(name)
    bench.listen('/clock', Clock)
    bench.listen('/tf')
    bench.listen('/tf_static', qos=QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    bench.wait(lambda: all(bench.node.count_subscribers(n) for n in names))
    bench.run(11.0)
    return names


def test_every_topic_delivers(bench, heard):
    missing = [n for n in heard if not bench.seen[n]]
    assert not missing
    late = [n for n in heard if hasattr(bench.last(n), 'header') and bench.last(n).header.stamp.sec < 4]
    assert not late


def test_numbers_have_the_signs_of_ros(bench, heard):
    rov, auv, boat = (bench.node.agents[n].sim for n in ('rov', 'auv', 'boat'))
    p = bench.last('/auv/ground_truth/odom')
    assert p.header.frame_id == 'map' and p.child_frame_id == 'auv/base_link'
    assert p.pose.pose.position.z == pytest.approx(-auv.position[2], abs=0.1) and p.twist.twist.linear.x > 1.0
    assert bench.last('/rov/imu/data').linear_acceleration.z == pytest.approx(9.81, abs=0.3)  # at rest: up
    assert bench.last('/auv/altimeter').range == pytest.approx(20.0 - auv.position[2], abs=0.8)
    q = bench.last('/boat/odom').pose.pose.orientation
    assert convert.heading(q) == pytest.approx(euler_from_rotation(boat.R)[2], abs=0.1)
    ctd = bench.last('/auv/ctd')
    assert ctd.temperature == pytest.approx(np.interp(auv.position[2], [0, 20], [20, 12]), abs=0.1) and 1480 < ctd.sound_speed < 1530
    profile = bench.last('/auv/adcp')
    assert not profile.upward and profile.velocity[1].x == pytest.approx(-auv.nu[0], abs=0.25)  # water comes from ahead
    mag = bench.last('/auv/imu/mag').magnetic_field
    assert 4.4e-5 < np.sqrt(mag.x ** 2 + mag.y ** 2 + mag.z ** 2) < 5.0e-5 and mag.z < 0.0  # T, down in the north
    assert bench.last('/rov/battery').current <= 0.05 and 14.0 < bench.last('/rov/battery').voltage < 17.5
    ranges = bench.last('/auv/lbl')
    assert [round(q.z) for q in ranges.position] == [-19, -19] and len(ranges.range) == 2
    image = bench.last('/auv/sidescan/image')
    assert image.encoding == 'mono8' and image.width == 200 and len(image.data) == image.width * image.height
    echo = bench.last('/rov/imaging_sonar')
    assert len(echo.echo) == 32 * 50 and echo.angle[0] > 0.0 > echo.angle[-1]
    assert rov.position[2] == pytest.approx(5.0, abs=0.6)


def test_tether_topics_or_the_cable_in_the_axes_of_ros(bench, heard):
    """From the boat at the surface to the ROV, x to the east and z up."""
    line = bench.last('/rov/tether')
    assert line.header.frame_id == 'map' and len(line.poses) == 21
    for end, vehicle in ((line.poses[0], 'boat'), (line.poses[-1], 'rov')):
        np.testing.assert_allclose(convert.ned(end.pose.position), bench.node.agents[vehicle].sim.position, atol=0.5)
    assert 0.0 < bench.last('/rov/tether/tension').data < 20.0


def test_frames_form_one_tree(bench, heard):
    child = {t.child_frame_id: t.header.frame_id for m in bench.seen['/tf'] + bench.seen['/tf_static'] for t in m.transforms}
    for v in ('rov', 'auv', 'boat'):
        assert child[f'{v}/base_link'] == 'map'
    assert child['boat/radar'] == 'map' and child['boat/sonar'] == 'boat/base_link' and child['rov/imaging_sonar'] == 'rov/base_link'


def test_robot_with_joints_and_drone(bench, heard):
    v, drone = bench.node.agents['eel'].sim.vehicle, bench.node.agents['drone'].sim
    m = bench.last('/eel/joint_states')
    assert m.name == [f'eel/joint_{i + 1}' for i in range(v.joints)] and len(m.position) == len(m.velocity) == v.joints
    np.testing.assert_allclose(m.position, v.inner[:v.joints], atol=0.02)
    poses = {t.child_frame_id: t for t in bench.last('/tf').transforms}
    links = [poses[f'eel/link_{i + 1}'].transform.translation for i in range(len(v.length))]
    gap = np.linalg.norm(np.diff([[p.x, p.y, p.z] for p in links], axis=0), axis=1)
    np.testing.assert_allclose(gap, 0.5 * (v.length[1:] + v.length[:-1]), atol=0.02)  # the robot is nearly straight
    bench.listen('/oceantwin/true_poses')
    bench.wait(lambda: bench.node.true_poses.get_subscription_count())
    bench.run(0.1)
    assert {'eel', 'eel_link_1', 'eel_link_9', 'drone'} <= {t.child_frame_id.split('/')[0] for t in bench.last('/oceantwin/true_poses').transforms}
    height = -drone.position[2]
    assert height == pytest.approx(10.0, abs=0.5) and bench.last('/drone/air_pressure').fluid_pressure == pytest.approx(101325.0 - 12.0 * height, abs=40.0)


# ---------------------------------------------------------------- commands

def test_velocity_goal_path_and_course(bench):
    user, agents = bench.user, bench.node.agents
    velocity, goal = user.create_publisher(Twist, '/rov/cmd_vel', 10), user.create_publisher(PoseStamped, '/rov/goal_pose', 10)
    course, path = user.create_publisher(Course, '/auv/cmd_course', 10), user.create_publisher(Path, '/boat/follow_path', 10)
    bench.wait(lambda: all(q.get_subscription_count() for q in (velocity, goal, course, path)))
    m = Twist()
    m.linear.x, m.linear.y = 0.3, 0.2  # ahead and to port
    for _ in range(16):  # as a joystick does
        velocity.publish(m)
        bench.wait(lambda: bench.node.queue)
        bench.run(0.5)
    nu = agents['rov'].sim.nu
    assert nu[0] == pytest.approx(0.3, abs=0.1) and nu[1] == pytest.approx(-0.2, abs=0.1)
    bench.run(6.0)  # without new messages it stops and holds its place
    assert np.linalg.norm(agents['rov'].sim.nu[:3]) < 0.1 and agents['rov'].pilot.status.mode == 'hold'
    g, start = PoseStamped(), agents['rov'].sim.position.copy()
    g.header.frame_id, g.pose.position = 'map', convert.point(start + [3.0, 0.0, 1.0])
    g.pose.orientation = convert.attitude([0.0, 0.0, pi / 2])
    goal.publish(g)
    c = Course(direction=pi / 2, speed=1.4, depth=9.0)
    course.publish(c)
    way = Path()
    way.header.frame_id = 'map'
    for n, e in ((0, 60), (30, 60)):
        way.poses.append(PoseStamped())
        way.poses[-1].pose.position = convert.point([n, e, 0.0])
    path.publish(way)
    bench.wait(lambda: len(bench.node.queue) == 3)
    bench.run(45.0)
    np.testing.assert_allclose(agents['rov'].sim.position, start + [3.0, 0.0, 1.0], atol=0.4)
    assert abs(euler_from_rotation(agents['rov'].sim.R)[2] - pi / 2) < 0.15
    auv = agents['auv'].sim
    assert abs(euler_from_rotation(auv.R)[2] - pi / 2) < 0.2 and auv.position[2] == pytest.approx(9.0, abs=0.8)
    assert agents['boat'].sim.position[1] > 45.0 and agents['boat'].pilot.status.mode == 'follow'


def test_wrong_commands_are_refused_and_change_nothing(bench):
    goal = bench.user.create_publisher(PoseStamped, '/boat/goal_pose', 10)
    actuators = bench.user.create_publisher(ActuatorCommand, '/boat/cmd_actuators', 10)
    bench.wait(lambda: goal.get_subscription_count() and actuators.get_subscription_count())
    before = bench.node.agents['boat'].pilot.status.mode
    m = PoseStamped()
    m.header.frame_id = 'odom'
    goal.publish(m)
    actuators.publish(ActuatorCommand(names=['no_such_motor'], values=[1.0]))
    actuators.publish(ActuatorCommand(values=[float('nan'), 1.0]))
    bench.wait(lambda: len(bench.node.queue) == 3)
    bench.run(0.1)
    assert bench.node.agents['boat'].pilot.status.mode == before and bench.node.agents['boat'].manual is None


def test_actuators_stop_when_no_command_comes(bench):
    boat = bench.node.agents['boat']
    p = bench.user.create_publisher(ActuatorCommand, '/boat/cmd_actuators', 10)
    bench.wait(p.get_subscription_count)
    p.publish(ActuatorCommand(values=[50.0, 50.0]))
    bench.wait(lambda: bench.node.queue)
    bench.run(0.5)
    np.testing.assert_allclose(boat.command, [50.0, 50.0])
    bench.run(1.0)  # longer than COMMAND_TIMEOUT in all
    np.testing.assert_allclose(boat.command, 0.0)
    assert bench.call(Trigger, '/boat/hold', Trigger.Request()).success
    bench.run(0.1)
    assert boat.manual is None


def test_a_fault_reaches_the_thruster_and_the_twin_finds_it(bench):
    rov = bench.node.agents['rov']
    bench.listen('/rov/twin')
    bench.wait(lambda: bench.node.count_subscribers('/rov/twin'))
    name = rov.sim.vehicle.command_names[2]
    assert not bench.call(SetActuatorFault, '/rov/set_actuator_fault', SetActuatorFault.Request(name='nothing', loss=0.5)).success
    assert not bench.call(SetActuatorFault, '/rov/set_actuator_fault', SetActuatorFault.Request(name=name, loss=1.5)).success
    assert bench.call(SetActuatorFault, '/rov/set_actuator_fault', SetActuatorFault.Request(name=name, loss=0.7)).success
    goal = bench.user.create_publisher(PoseStamped, '/rov/goal_pose', 10)
    bench.wait(goal.get_subscription_count)
    g = PoseStamped()
    g.pose.position = convert.point(rov.sim.position + [6.0, 4.0, 0.0])
    goal.publish(g)
    bench.wait(lambda: bench.node.queue)
    bench.run(60.0, until=lambda: 2 in rov.twin.diagnosis.faulty or name in rov.twin.diagnosis.faulty)
    bench.run(0.2)
    m = bench.last('/rov/twin')
    assert m.actuators[2] == name and m.loss[2] == pytest.approx(0.7, abs=0.3)


def test_the_gripper_takes_an_object_and_lets_it_go(bench):
    a, o = bench.node.agents['rov'], bench.node.objects['sample']
    for topic in ('/rov/gripper/holds', '/rov/gripper/load', '/rov/gripper/width', '/oceantwin/objects', '/oceantwin/true_poses'):
        bench.listen(topic)
    o.position, o.velocity = a.gripper.position, np.zeros(3)
    assert bench.call(Trigger, '/rov/gripper/close', Trigger.Request()).success
    bench.run(3.0)
    assert a.gripper.held is o and bench.last('/rov/gripper/holds').data == 'sample'
    assert bench.last('/rov/gripper/width').data == pytest.approx(0.04) and 0.0 < bench.last('/rov/gripper/load').data < 10.0
    marker, poses = bench.last('/oceantwin/objects').markers[0], {t.child_frame_id: t.transform for t in bench.last('/oceantwin/true_poses').transforms}
    p = convert.world_vector(o.position)
    for q in (marker.pose.position, poses['sample'].translation):
        assert [q.x, q.y, q.z] == pytest.approx([p.x, p.y, p.z], abs=0.1)
    assert bench.call(Trigger, '/rov/gripper/open', Trigger.Request()).success
    bench.run(3.0)
    assert a.gripper.held is None and bench.last('/rov/gripper/holds').data == '' and o.position[2] > a.sim.position[2] + 0.5


def test_a_hit_stops_the_vehicle_and_stands_in_the_log(bench):
    sim = bench.node.agents['auv'].sim
    bench.listen('/rosout')
    before = bench.node.hits['auv']
    sim.position = np.array([sim.position[0], sim.position[1], 19.85])
    sim.nu = np.array([1.0, 0.0, 0.5, 0.0, 0.0, 0.0])
    bench.run(1.0)
    assert bench.node.hits['auv'] == len(sim.contact.log) > before and sim.position[2] < 19.95
    assert bench.wait(lambda: any('auv touched ground with 0.' in m.msg for m in bench.seen['/rosout']))


# ---------------------------------------------------------------- services and the program

def test_pause_and_reset(bench):
    assert bench.call(SetBool, '/oceantwin/pause', SetBool.Request(data=True)).message == 'paused' and bench.node.paused
    assert bench.call(SetBool, '/oceantwin/pause', SetBool.Request(data=False)).message == 'running'
    assert bench.call(Trigger, '/oceantwin/reset', Trigger.Request()).success
    bench.listen('/auv/ground_truth/odom')
    bench.wait(lambda: bench.node.count_subscribers('/auv/ground_truth/odom'))
    bench.seen['/auv/ground_truth/odom'].clear()
    bench.run(0.2)
    m = bench.last('/auv/ground_truth/odom')
    assert m.header.stamp.sec == 0 and m.pose.pose.position.y == pytest.approx(-20.0, abs=1.0)


def test_rviz_settings_have_every_vehicle(scenario, tmp_path):
    from oceantwin_ros.rviz import write
    assert write(str(scenario), tmp_path / 'a.rviz') == 'rov'
    text = (tmp_path / 'a.rviz').read_text()
    for topic in ('/rov/robot_description', '/auv/multibeam/points', '/auv/sidescan/image', '/rov/imaging_sonar/image', '/boat/radar/points'):
        assert topic in text


def test_the_program_keeps_the_time(scenario):
    """The installed program in its own process: five times as fast as the clock on the wall.

    With the monotonic clock, because the system clock of WSL sometimes jumps.
    """
    code = 'from oceantwin_ros.simulator import main; main()'
    env = {**os.environ, 'ROS_DOMAIN_ID': '78'}
    program = subprocess.Popen([sys.executable, '-c', code, '--ros-args', '-p', f'scenario:={scenario}', '-p', 'real_time_factor:=5.0'], env=env)
    listener = (
        'import time, rclpy\nfrom rosgraph_msgs.msg import Clock\nfrom nav_msgs.msg import Odometry\nrclpy.init()\nn = rclpy.create_node("listener")\nt, o = [], []\n'
        'n.create_subscription(Clock, "/clock", lambda m: t.append((time.monotonic(), m.clock.sec + 1e-9 * m.clock.nanosec)), 10)\n'
        'n.create_subscription(Odometry, "/auv/odom", o.append, 10)\nend = time.monotonic() + 60\n'
        'while time.monotonic() < end and (len(t) < 2 or t[-1][0] - t[0][0] < 4): rclpy.spin_once(n, timeout_sec=0.1)\n'
        'print((t[-1][1] - t[0][1]) / (t[-1][0] - t[0][0]), len(o))')
    try:
        out = subprocess.run([sys.executable, '-c', listener], env=env, capture_output=True, text=True, timeout=80)
        factor, count = out.stdout.split()
        assert 0.5 < float(factor) < 5.6 and int(count) > 10, out.stdout + out.stderr
        program.send_signal(signal.SIGINT)
        program.wait(15)
    finally:
        program.kill()
