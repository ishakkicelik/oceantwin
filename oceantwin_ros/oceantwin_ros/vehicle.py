"""Topics and services of one vehicle."""
from array import array
from collections import deque
from math import inf, pi

import numpy as np
from geometry_msgs.msg import (PoseStamped, PoseWithCovarianceStamped, Quaternion, TransformStamped, Twist,
                               TwistWithCovarianceStamped)
from nav_msgs.msg import Odometry, Path
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import (BatteryState, FluidPressure, Image, Imu, JointState, LaserScan, MagneticField, NavSatFix, NavSatStatus, PointCloud2,
                             Range)
from std_msgs.msg import ColorRGBA, Float64, Float64MultiArray, MultiArrayDimension, String
from std_srvs.srv import Trigger
from visualization_msgs.msg import Marker

try:
    from vision_msgs.msg import Detection2D, Detection2DArray, ObjectHypothesisWithPose
except ImportError:  # only for the true boxes in the pictures
    Detection2DArray = None

from oceantwin_core import rig
from oceantwin_core.echo import as_fan, waterfall
from oceantwin_core.frames import euler_from_rotation, quaternion_from_rotation
from oceantwin_core.mesh import material_of, srgb
from oceantwin_core.sensors import ned_to_geodetic
from oceantwin_msgs.msg import (AcousticRanges, ActuatorCommand, AisReport, AisReports, Course, Ctd, Dvl, MissionStatus, SideScan, SonarEcho,
                                SoundLevels, TwinState, WaterClarity, WaterProfile, Wind)
from oceantwin_msgs.srv import SetActuatorFault

from .convert import (MAP, SWAP, attitude, body_vector, cloud, covariance, header, heading, ned, picture, point, quaternion,
                      turned_down, world_vector)

LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
FREE = ('rov', 'snake', 'drone')  # they move to all sides and can turn on the spot
COMMAND_TIMEOUT = 1.0  # s without a message before the actuators stop


def description(name, agent):
    """URDF with the 3-D model. One link is enough, because all sensors report in its axes. A robot with joints has one more for each part."""
    v = agent.sim.vehicle
    L, B, H = v.size
    if v.joints:
        out = f'<?xml version="1.0"?><robot name="{name}"><link name="{name}/base_link"/>'
        for i, length in enumerate(v.length):
            shape = f'<origin rpy="0 {pi / 2} 0"/><geometry><cylinder radius="{v.radius}" length="{length:.3f}"/></geometry>'
            paint = '<material name="black"><color rgba="0.12 0.12 0.13 1"/></material>' if i % 2 else '<material name="yellow"><color rgba="0.95 0.7 0.1 1"/></material>'
            out += (f'<link name="{name}/link_{i + 1}"><visual>{shape}{paint}</visual><collision>{shape}</collision></link>'
                    f'<joint name="{name}/to_link_{i + 1}" type="floating"><parent link="{name}/base_link"/><child link="{name}/link_{i + 1}"/></joint>')
        return out + '</robot>'
    if v.kind == 'platform':
        return platform(name, agent.sim)
    mesh = f"package://oceantwin_core/models/{v.cfg.get('model', v.name)}.glb"
    # The model file has y up and z to starboard.
    return (f'<?xml version="1.0"?><robot name="{name}"><link name="{name}/base_link">'
            f'<visual><origin rpy="{pi / 2} 0 0"/><geometry><mesh filename="{mesh}"/></geometry></visual>'
            f'<collision><geometry><box size="{L:.3f} {B:.3f} {H:.3f}"/></geometry></collision></link></robot>')


def platform(name, sim):
    """URDF of a platform from cylinders and boxes, with one more link for the nacelle and for every blade. The lines are markers."""
    def look(p):
        r, g, b = srgb(material_of(p['material'])[:3])
        if p['shape'] == 'box':
            R, middle = np.asarray(p.get('axes', np.eye(3)), float), np.asarray(p['center'], float)
            x, y, z = p['size']
            shape = f'<box size="{x:.3f} {y:.3f} {z:.3f}"/>'
        else:
            a, b_ = np.asarray(p['a'], float), np.asarray(p['b'], float)
            length, middle = np.linalg.norm(b_ - a), 0.5 * (a + b_)
            z = (b_ - a) / length
            x = np.cross(z, [1.0, 0.0, 0.0] if abs(z[0]) < 0.9 else [0.0, 1.0, 0.0])
            x /= np.linalg.norm(x)
            R = np.column_stack([x, np.cross(z, x), z])
            shape = f'<cylinder radius="{0.5 * (p["radius"] + p["top"]):.3f}" length="{length:.3f}"/>'
        F = np.diag([1.0, -1.0, -1.0])
        roll, pitch, yaw = euler_from_rotation(F @ R @ F)
        x, y, z = F @ middle
        return (f'<visual><origin xyz="{x:.3f} {y:.3f} {z:.3f}" rpy="{roll:.5f} {pitch:.5f} {yaw:.5f}"/><geometry>{shape}</geometry>'
                f'<material name="{p["material"]}"><color rgba="{r:.3f} {g:.3f} {b:.3f} 1"/></material></visual>')

    def link(part, shapes):
        return (f'<link name="{name}/{part}">{"".join(map(look, shapes))}</link>'
                f'<joint name="{name}/to_{part}" type="floating"><parent link="{name}/base_link"/><child link="{name}/{part}"/></joint>')
    out = f'<?xml version="1.0"?><robot name="{name}"><link name="{name}/base_link">' + ''.join(map(look, rig.fixed(sim.vehicle))) + '</link>'
    t = getattr(sim.vehicle, 'turbine', None)
    if t is not None:
        out += link('nacelle', rig.nacelle(t))
        rows = t.cfg['blade'][::3]
        shape = [{'shape': 'box', 'center': [0.5 * (a[0] + b[0]), 0.0, 0.0], 'size': [b[0] - a[0], 0.5 * (a[3] + b[3]), max(0.2 * a[3], 0.2)], 'material': 'steel_white'} for a, b in zip(rows[:-1], rows[1:])]
        for k in range(t._rotor['blades']):
            out += link(f'blade_{k + 1}', shape)
    return out + '</robot>'


class VehicleInterface:
    """Publishes the sensors and the state of one vehicle and passes commands to its autopilot.

    Commands arrive in another thread. They wait in the queue of the node until the next step.
    """

    def __init__(self, node, name, agent, origin, member=False):
        self.node, self.name, self.agent, self.origin = node, name, agent, origin
        self.frame, self.member = f'{name}/base_link', member
        self.t_command = None
        s = agent.sensors.settings
        out = {'odom': Odometry, 'ground_truth/odom': Odometry, 'actuator_states': ActuatorCommand, 'status': MissionStatus}
        out.update({topic: kind for sensor, topic, kind in (
            ('imu', 'imu/data', Imu), ('pressure', 'pressure', FluidPressure), ('barometer', 'air_pressure', FluidPressure), ('dvl', 'dvl', Dvl),
            ('dvl', 'dvl/twist', TwistWithCovarianceStamped), ('gnss', 'gnss/fix', NavSatFix),
            ('gnss', 'gnss/velocity', TwistWithCovarianceStamped), ('gnss', 'gnss/pose', PoseWithCovarianceStamped),
            ('usbl', 'usbl/pose', PoseWithCovarianceStamped), ('altimeter', 'altimeter', Range),
            ('sonar', 'sonar/points', PointCloud2), ('sonar', 'sonar/scan', LaserScan), ('multibeam', 'multibeam/points', PointCloud2),
            ('lidar', 'lidar/points', PointCloud2), ('radar', 'radar/points', PointCloud2),
            ('radar', 'radar/scan', LaserScan), ('ais', 'ais', AisReports), ('ctd', 'ctd', Ctd), ('adcp', 'adcp', WaterProfile),
            ('anemometer', 'wind', Wind), ('magnetometer', 'imu/mag', MagneticField), ('transmissometer', 'water_clarity', WaterClarity),
            ('hydrophone', 'sound_levels', SoundLevels), ('lbl', 'lbl', AcousticRanges), ('battery', 'battery', BatteryState),
            ('sidescan', 'sidescan', SideScan), ('sidescan', 'sidescan/image', Image), ('imaging_sonar', 'imaging_sonar', SonarEcho),
            ('imaging_sonar', 'imaging_sonar/image', Image)) if sensor in s})
        self.lines = deque(maxlen=400)  # the last pings of the side-scan sonar for its picture
        if agent.twin is not None:
            out['twin'] = TwinState
        if agent.tether is not None:
            out.update({'tether': Path, 'tether/tension': Float64})
        if agent.sim.mooring is not None:
            out.update({'mooring/lines': Marker, 'mooring/tension': Float64MultiArray})
        if agent.sim.vehicle.joints:
            out['joint_states'] = JointState
        if agent.gripper is not None:
            out.update({'gripper/width': Float64, 'gripper/load': Float64, 'gripper/holds': String})
        out.update({n: getattr(o, 'ros_type', Float64MultiArray) for n, o in agent.sensors.own.items()})  # sensors of the user
        self.out = {topic: node.create_publisher(kind, f'{name}/{topic}', qos_profile_sensor_data if topic.endswith(('points', 'scan', 'image'))
                                                 else 10) for topic, kind in out.items()}
        self.boxes = {} if Detection2DArray is None else {
            c: node.create_publisher(Detection2DArray, f'{name}/{c}/true_boxes', qos_profile_sensor_data) for c in agent.cameras}
        self.model = node.create_publisher(String, f'{name}/robot_description', LATCHED)
        self.model.publish(String(data=description(name, agent)))
        self.route = node.create_publisher(Path, f'{name}/route', LATCHED)
        self.plans = node.create_publisher(Marker, f'{name}/plans', 1) if agent.planner is not None else None
        self.attach(agent)
        node.create_subscription(ActuatorCommand, f'{name}/cmd_actuators', self._later(self.on_actuators), 10)
        node.create_service(SetActuatorFault, f'{name}/set_actuator_fault', self.on_fault)
        if member:
            return  # the swarm sets the course of its members
        node.create_subscription(Twist, f'{name}/cmd_vel', self._later(self.on_velocity), 10)
        node.create_subscription(PoseStamped, f'{name}/goal_pose', self._later(self.on_goal), 10)
        node.create_subscription(Path, f'{name}/follow_path', self._later(self.on_path), 10)
        node.create_subscription(Course, f'{name}/cmd_course', self._later(self.on_course), 10)
        if agent.gripper is not None:
            for action in ('open', 'close'):
                node.create_service(Trigger, f'{name}/gripper/{action}', self._jaws(action))
        for action in ('hold', 'stop'):
            node.create_service(Trigger, f'{name}/{action}', self._trigger(action))

    def attach(self, agent):
        """Use this agent, also after a reset of the simulation."""
        self.agent, self.t_command = agent, None
        self.lines.clear()
        if agent.path is not None:
            self.show_route(agent.path)

    # -------------------------------------------------------------- commands
    def _later(self, action):
        return lambda message: self.node.queue.append(lambda: self._guarded(action, message))

    def _guarded(self, action, message):
        try:
            action(message)
        except (ValueError, IndexError) as e:
            self.node.get_logger().error(f'{self.name}: command not accepted: {e}')

    def _automatic(self):
        """The autopilot takes over again. The mission carry ends."""
        self.agent.manual = self.t_command = self.agent.carry = None

    def _jaws(self, action):
        def run(request, response):
            self.node.queue.append(lambda: getattr(self.agent.gripper, action)())
            response.success = True
            return response
        return run

    def _trigger(self, action):
        def run(request, response):
            self.node.queue.append(lambda: (self._automatic(), getattr(self.agent.pilot, action)()))
            response.success = True
            return response
        return run

    def _check_frame(self, h):
        if h.frame_id not in ('', MAP):
            raise ValueError(f"the frame must be '{MAP}', not '{h.frame_id}'")

    def on_velocity(self, m):
        self._automatic()
        self.agent.pilot.set_velocity(m.linear.x, -m.linear.y, -m.linear.z, -m.angular.z)

    def on_goal(self, m):
        self._check_frame(m.header)
        p = ned(m.pose.position)
        if self.agent.sim.vehicle.on_surface:
            p[2] = 0.0
        elif m.pose.position.z == 0.0:
            p[2] = self.agent.sim.position[2]  # a goal clicked on the map has no depth
        self._automatic()
        self.agent.pilot.go_to(p, heading(m.pose.orientation))
        self.show_route([self.agent.sim.position, p])

    def on_path(self, m):
        self._check_frame(m.header)
        points = [ned(q.pose.position) for q in m.poses]
        self._automatic()
        if self.agent.kind in FREE:
            turns = [heading(q.pose.orientation) for q in m.poses]
            points = [p if h is None else np.append(p, h) for p, h in zip(points, turns)]
        self.agent.pilot.follow(points)
        self.show_route([self.agent.sim.position, *[p[:3] for p in points]])

    def on_course(self, m):
        self._automatic()
        pilot, speed = self.agent.pilot, m.speed or None
        if m.over_ground:
            if self.agent.kind in FREE:
                raise ValueError(f'{self.agent.sim.vehicle.name} can keep a heading, not a course over ground')
            pilot.keep_course(m.direction, speed, m.depth)
        else:
            pilot.keep_heading(m.direction, speed, m.depth)

    def on_actuators(self, m):
        v = self.agent.sim.vehicle
        values = np.array(m.values, float)
        if len(m.names):
            order = [v.command_names.index(n) for n in m.names]  # ValueError for a wrong name
            values, given = np.zeros(v.command.size), values
            if len(given) != len(order):
                raise ValueError('names and values have different lengths')
            values[order] = given
        if values.size != v.command.size or not np.all(np.isfinite(values)):
            raise ValueError(f'{v.command.size} finite values are needed: {list(v.command_names)}')
        self.agent.manual, self.t_command, self.agent.carry = values, self.agent.sim.t, None

    def on_fault(self, request, response):
        names = self.agent.sim.vehicle.command_names
        if request.name not in names or not 0.0 <= request.loss <= 1.0:
            response.success, response.message = False, f'name must be one of {list(names)}, loss between 0 and 1'
            return response
        i = names.index(request.name)

        def change():
            self.agent.faults = [f for f in self.agent.faults if f['actuator'] != i]
            self.agent.faults.append({'actuator': i, 'loss': request.loss})
        self.node.queue.append(change)
        response.success, response.message = True, f'{request.name} loses {100 * request.loss:.0f} % of its effect'
        return response

    def show_route(self, points):
        m = Path(header=header(self.agent.sim.t, MAP))
        for p in points:
            q = PoseStamped(header=m.header)
            q.pose.position, q.pose.orientation.w = point(p[:3]), 1.0
            m.poses.append(q)
        self.route.publish(m)

    def show_plans(self):
        """The ways that the planner thinks about as white lines, the chosen one in orange."""
        a, m = self.agent, Marker(header=header(self.agent.sim.t, MAP), ns='plans', type=Marker.LINE_LIST, action=Marker.ADD)
        way, ways = getattr(a.planner, 'way', None), getattr(a.planner, 'ways', None)
        if way is None or a.pilot.detour is None:
            m.action = Marker.DELETE
        else:
            m.pose.orientation.w, m.scale.x = 1.0, 0.04 * float(a.sim.vehicle.size[1])
            depth = a.sim.position[2] - (0.3 if a.sim.vehicle.on_surface else 0.0)
            some = [] if ways is None else list(ways[::max(1, len(ways) // 20)])
            for line, c in [(way, (1.0, 0.42, 0.04, 1.0)), *((w, (1.0, 1.0, 1.0, 0.5)) for w in some)]:
                points = [point((p[0], p[1], depth)) for p in np.asarray(line, float)]
                m.points += [p for pair in zip(points, points[1:]) for p in pair]
                m.colors += [ColorRGBA(r=c[0], g=c[1], b=c[2], a=c[3])] * (2 * len(points) - 2)
        self.plans.publish(m)

    def before_step(self):
        if self.t_command is not None and self.agent.sim.t - self.t_command > COMMAND_TIMEOUT:
            self.agent.manual, self.t_command = np.zeros(self.agent.command.size), None
            self.node.get_logger().warning(f'{self.name}: no actuator commands any more, all actuators stop')

    # -------------------------------------------------------------- state
    def transforms(self, truth=False):
        """Pose of the vehicle, from the navigation or the true one, and of the radar, which stays level."""
        sim, nav = self.agent.sim, self.agent.navigation
        p, R = (sim.position, sim.R) if truth or nav is None else (nav.position, nav.R)
        out = [TransformStamped(header=header(sim.t, MAP), child_frame_id=self.frame)]
        out[0].transform.translation, out[0].transform.rotation = world_vector(p), quaternion(R)
        sensors = self.agent.sensors
        if 'radar' in sensors.settings:
            m = TransformStamped(header=header(sim.t, MAP), child_frame_id=f'{self.name}/radar')
            m.transform.translation = world_vector(p + R @ sensors.mount('radar', sim.vehicle))
            m.transform.rotation = attitude([0.0, 0.0, euler_from_rotation(R)[2]])
            out.append(m)
        if sim.vehicle.joints:
            out += self.link_poses(p, R, f'{self.name}/link_')
        if self.agent.kind == 'platform':
            out += [t for t in self.part_poses(f'{self.name}/', (p, R)) if '/line_' not in t.child_frame_id]
        return out

    def part_poses(self, name, place=None):
        """Poses of the nacelle, the blades and the pieces of the mooring lines of a platform."""
        out = []
        for part, q, T in rig.moving(self.agent.sim, place):
            m = TransformStamped(header=header(self.agent.sim.t, MAP), child_frame_id=name + part)
            m.transform.translation, m.transform.rotation = world_vector(q), quaternion(T)
            out.append(m)
        return out

    def link_poses(self, p, R, name):
        """Poses of the parts of a robot with joints."""
        out, (middle, turn) = [], self.agent.sim.vehicle.middles()
        for i, (q, T) in enumerate(zip(p + middle @ R.T, R @ turn)):
            m = TransformStamped(header=header(self.agent.sim.t, MAP), child_frame_id=f'{name}{i + 1}')
            m.transform.translation, m.transform.rotation = world_vector(q), quaternion(T)
            out.append(m)
        return out

    def publish_boxes(self, others):
        """What each camera sees, for the training and the test of a detector."""
        sim = self.agent.sim
        for name, publisher in self.boxes.items():
            if not publisher.get_subscription_count():
                continue
            h = header(sim.t, f'{self.name}/{name}')
            out = Detection2DArray(header=h)
            for b in self.agent.cameras[name].boxes(sim, others, objects=self.agent.objects):
                d, r = Detection2D(header=h, id=b['id']), ObjectHypothesisWithPose()
                r.hypothesis.class_id, r.hypothesis.score = b['label'], 1.0
                r.pose.pose.position.x, r.pose.pose.position.y, r.pose.pose.position.z = b['point']
                left, top, right, bottom = b['box']
                d.bbox.center.position.x, d.bbox.center.position.y = 0.5 * (left + right), 0.5 * (top + bottom)
                d.bbox.size_x, d.bbox.size_y = right - left, bottom - top
                d.results.append(r)
                out.detections.append(d)
            publisher.publish(out)

    def static_transforms(self):
        """The cameras and the forward-looking sonars on the vehicle."""
        sensors, out = self.agent.sensors, []
        for name, c in self.agent.cameras.items():  # x to the right of the picture, y down, z along the view (REP 103)
            m = TransformStamped(header=header(0.0, self.frame), child_frame_id=f'{self.name}/{name}')
            m.transform.translation = body_vector(c.position)
            w, x, y, z = quaternion_from_rotation(np.diag([1.0, -1.0, -1.0]) @ c.R)
            m.transform.rotation = Quaternion(w=float(w), x=float(x), y=float(y), z=float(z))
            out.append(m)
        for name in ('sonar', 'imaging_sonar'):
            if name in sensors.settings:
                m = TransformStamped(header=header(0.0, self.frame), child_frame_id=f'{self.name}/{name}')
                m.transform.translation = body_vector(sensors.mount(name, self.agent.sim.vehicle))
                m.transform.rotation = turned_down(np.radians(sensors.settings[name]['tilt']))
                out.append(m)
        return out

    def _odometry(self, position, R, nu):
        m = Odometry(header=header(self.agent.sim.t, MAP), child_frame_id=self.frame)
        m.pose.pose.position, m.pose.pose.orientation = point(position), quaternion(R)
        m.twist.twist.linear, m.twist.twist.angular = body_vector(nu[:3]), body_vector(nu[3:])
        return m

    def publish_state(self):
        a = self.agent
        sim, nav, t = a.sim, a.navigation, a.sim.t
        m = self._odometry(sim.position, sim.R, sim.nu)
        self.out['ground_truth/odom'].publish(m)
        if nav is not None and nav.force is not None:
            m = self._odometry(nav.position, nav.R, nav.nu)
            flip = np.array([1.0, 1.0, -1.0])
            P = nav.P[np.ix_(SWAP, SWAP)] * np.outer(flip, flip)
            V = nav.R.T @ nav.P[3:6, 3:6] @ nav.R * np.outer([1, -1, -1], [1, -1, -1])
            sigma = np.square(a.sensors.settings['ahrs']['noise'])
            m.pose.covariance = covariance(P, sigma)
            m.twist.covariance = covariance(V, [a.sensors.settings['imu']['gyro_noise'] ** 2] * 3)
        self.out['odom'].publish(m)
        v = sim.vehicle
        self.out['actuator_states'].publish(ActuatorCommand(header=header(t, self.frame), names=list(v.command_names),
                                                            values=[float(x) for x in a.command]))
        if v.joints:
            n = v.joints
            self.out['joint_states'].publish(JointState(header=header(t, self.frame), name=[f'{self.name}/joint_{i + 1}' for i in range(n)],
                                                        position=v.inner[:n].tolist(), velocity=v.inner[n:2 * n].tolist()))
        s = a.pilot.status
        self.out['status'].publish(MissionStatus(
            header=header(t, MAP), mode=s.mode if a.manual is None else 'actuators', finished=bool(a.finished),
            waypoint=int(s.waypoint), cross_track_error=float(s.cross_track_error), distance_to_go=float(s.distance_to_go)))
        if a.tether is not None:
            m = Path(header=header(t, MAP))
            for p in a.tether.positions if a.tether.broken is None else ():
                q = PoseStamped(header=m.header)
                q.pose.position, q.pose.orientation.w = point(p), 1.0
                m.poses.append(q)
            self.out['tether'].publish(m)
            self.out['tether/tension'].publish(Float64(data=float(a.tether.tension[-1])))  # N, at the vehicle
        if a.sim.mooring is not None:
            m = Marker(header=header(t, MAP), ns='mooring', type=Marker.LINE_LIST, action=Marker.ADD)
            m.pose.orientation.w, m.scale.x, m.color = 1.0, 0.3, ColorRGBA(r=0.75, g=0.6, b=0.35, a=1.0)
            for line in a.sim.mooring.points():
                if np.isfinite(line).all():
                    q = [point(p) for p in line]
                    m.points += [p for pair in zip(q[:-1], q[1:]) for p in pair]
            self.out['mooring/lines'].publish(m)
            self.out['mooring/tension'].publish(Float64MultiArray(data=[float(x) for x in a.sim.mooring.tension[:, 0]]))  # N, at the platform
        if a.gripper is not None:
            g = a.gripper
            self.out['gripper/width'].publish(Float64(data=float(g.width)))  # m, between the jaws
            self.out['gripper/load'].publish(Float64(data=float(g.load)))  # N, that the friction of the jaws carries
            self.out['gripper/holds'].publish(String(data=g.held.name if g.held is not None else ''))
        if a.twin is not None:
            d = a.twin.diagnosis
            m = TwinState(header=header(t, MAP), extra_weight=d.extra_weight, actuators=list(v.command_names),
                          loss=d.actuator_loss.tolist(), loss_sigma=d.actuator_sigma.tolist(), faulty=d.faulty)
            m.current = world_vector([*d.current, 0.0])
            m.current_sigma.x, m.current_sigma.y = float(d.current_sigma[1]), float(d.current_sigma[0])
            self.out['twin'].publish(m)

    # -------------------------------------------------------------- sensors
    def publish_sensors(self):
        for name, value in self.agent.measurements.items():
            if name in self.agent.sensors.own:
                self._own(name, value)
            elif name != 'ahrs':
                getattr(self, '_' + name)(value, self.agent.sensors.settings[name])

    def _own(self, name, d):
        """A sensor of the user: its own message, or all numbers in the order of the names in the layout."""
        sensor = self.agent.sensors.own[name]
        if hasattr(sensor, 'to_ros'):
            self.out[name].publish(sensor.to_ros(d, header(d['time'], self.frame)))
            return
        m = Float64MultiArray()
        for key, value in d.items():
            value = np.ravel(np.asarray(value, float))
            m.layout.dim.append(MultiArrayDimension(label=key, size=value.size, stride=value.size))
            m.data.extend(value.tolist())
        self.out[name].publish(m)

    def _imu(self, d, s):
        m = Imu(header=header(d['time'], self.frame))
        ahrs = self.agent.sensors.last.get('ahrs')
        if ahrs is None:
            m.orientation_covariance[0] = -1.0  # no orientation
        else:
            m.orientation = attitude(ahrs['euler'])
            m.orientation_covariance = np.diag(np.square(self.agent.sensors.settings['ahrs']['noise'])).ravel()
        m.angular_velocity, m.linear_acceleration = body_vector(d['angular_velocity']), body_vector(d['acceleration'])
        m.angular_velocity_covariance = (s['gyro_noise'] ** 2 * np.eye(3)).ravel()
        m.linear_acceleration_covariance = (s['accel_noise'] ** 2 * np.eye(3)).ravel()
        self.out['imu/data'].publish(m)

    def _pressure(self, d, s):
        self.out['pressure'].publish(FluidPressure(header=header(d['time'], self.frame), fluid_pressure=float(d['pressure']),
                                                   variance=float(s['noise']) ** 2))

    def _barometer(self, d, s):
        self.out['air_pressure'].publish(FluidPressure(header=header(d['time'], self.frame), fluid_pressure=float(d['pressure']),
                                                       variance=float(s['noise']) ** 2))

    def _dvl(self, d, s):
        m = Dvl(header=header(d['time'], self.frame), velocity=body_vector(d['velocity']), altitude=float(d['altitude']))
        m.velocity_covariance = (s['noise'] ** 2 * np.eye(3)).ravel()
        self.out['dvl'].publish(m)
        t = TwistWithCovarianceStamped(header=m.header)
        t.twist.twist.linear, t.twist.covariance = m.velocity, covariance([s['noise'] ** 2] * 3)
        self.out['dvl/twist'].publish(t)

    def _gnss(self, d, s):
        n, e = d['position']
        lat, lon = ned_to_geodetic(self.origin, n, e)
        var = float(s['noise']) ** 2
        m = NavSatFix(header=header(d['time'], self.frame), latitude=float(lat), longitude=float(lon), altitude=float(self.origin[2]))
        m.status.status, m.status.service = NavSatStatus.STATUS_FIX, NavSatStatus.SERVICE_GPS
        m.position_covariance = np.diag([var, var, 4.0 * var]).ravel()
        m.position_covariance_type = NavSatFix.COVARIANCE_TYPE_APPROXIMATED
        self.out['gnss/fix'].publish(m)
        p = PoseWithCovarianceStamped(header=header(d['time'], MAP))
        p.pose.pose.position, p.pose.pose.orientation.w = point([n, e, 0.0]), 1.0
        p.pose.covariance = covariance([var, var, 1e6], [1e6] * 3)  # height and attitude are not measured
        self.out['gnss/pose'].publish(p)
        v = TwistWithCovarianceStamped(header=header(d['time'], MAP))
        v.twist.twist.linear = world_vector([*d['velocity'], 0.0])
        v.twist.covariance = covariance([s['velocity_noise'] ** 2] * 2 + [1e6], [1e6] * 3)
        self.out['gnss/velocity'].publish(v)

    def _usbl(self, d, s):
        m = PoseWithCovarianceStamped(header=header(d['time'], MAP))
        m.pose.pose.position, m.pose.pose.orientation.w = point(d['position']), 1.0
        m.pose.covariance = covariance([d['sigma'] ** 2] * 3, [1e6] * 3)
        self.out['usbl/pose'].publish(m)

    def _altimeter(self, d, s):
        self.out['altimeter'].publish(Range(header=header(d['time'], self.frame), radiation_type=Range.ULTRASOUND,
                                            max_range=float(s['max_range']), range=float(d['altitude'])))

    def _points(self, sensor, d):
        self.out[sensor + '/points'].publish(cloud(d['points'], d['time'], f'{self.name}/radar' if sensor == 'radar' else self.frame))

    def _scan(self, sensor, d, s):
        """Flat scan: ROS counts the angle to the left, so the order of the beams is turned around."""
        r, n = np.asarray(d['ranges'], float), s['beams']
        whole = s.get('fov', 360.0) >= 360.0
        half = pi if whole else np.radians(s['fov']) / 2.0
        step = 2.0 * half / (n if whole else n - 1)
        first = -half + step if whole else -half
        m = LaserScan(header=header(d['time'], f'{self.name}/{sensor}'), angle_min=first, angle_max=first + (n - 1) * step, angle_increment=step,
                      range_max=float(s['max_range']), scan_time=1.0 / s['rate'])
        m.ranges = np.where(np.isfinite(r[::-1]), r[::-1], inf).astype(np.float32).tolist()
        self.out[sensor + '/scan'].publish(m)

    def _sonar(self, d, s):
        self._points('sonar', d)
        self._scan('sonar', d, s)

    def _multibeam(self, d, s):
        self._points('multibeam', d)

    def _lidar(self, d, s):
        self._points('lidar', d)

    def _radar(self, d, s):
        self._points('radar', d)
        self._scan('radar', d, s)

    def _ais(self, d, s):
        m = AisReports(header=header(d['time'], MAP))
        for x in d['targets']:
            m.vessels.append(AisReport(name=x['name'], position=point([*x['position'], 0.0]), speed=x['speed'], course=x['course'],
                                       heading=x['heading'], length=x['length'], beam=x['beam']))
        self.out['ais'].publish(m)

    def _ctd(self, d, s):
        self.out['ctd'].publish(Ctd(header=header(d['time'], self.frame), **{k: float(d[k]) for k in (
            'temperature', 'conductivity', 'pressure', 'salinity', 'sound_speed', 'density')}))

    def _adcp(self, d, s):
        self.out['adcp'].publish(WaterProfile(header=header(d['time'], self.frame), upward=bool(s['up']), distance=d['distance'].tolist(),
                                              velocity=[body_vector(v) for v in d['velocity']], error_velocity=d['error'].tolist()))

    def _anemometer(self, d, s):
        self.out['wind'].publish(Wind(header=header(d['time'], self.frame), velocity=body_vector(d['velocity']), speed=float(d['speed']),
                                      direction=float(d['direction']), height=float(d['height'])))

    def _magnetometer(self, d, s):
        m = MagneticField(header=header(d['time'], self.frame), magnetic_field=body_vector(1e-9 * d['field']))  # T
        m.magnetic_field_covariance = ((1e-9 * s['noise']) ** 2 * np.eye(3)).ravel()
        self.out['imu/mag'].publish(m)

    def _transmissometer(self, d, s):
        self.out['water_clarity'].publish(WaterClarity(header=header(d['time'], self.frame), **{k: float(d[k]) for k in (
            'attenuation', 'transmission', 'visibility')}))

    def _hydrophone(self, d, s):
        self.out['sound_levels'].publish(SoundLevels(header=header(d['time'], self.frame), frequency=d['frequency'].tolist(),
                                                     level=d['level'].tolist(), total=float(d['total'])))

    def _lbl(self, d, s):
        self.out['lbl'].publish(AcousticRanges(header=header(d['time'], MAP), transponder=d['numbers'].tolist(), position=[point(p) for p in d['places']],
                                               range=d['ranges'].tolist(), sigma=d['sigma'].tolist()))

    def _battery(self, d, s):
        """ROS counts a current that leaves the battery as negative, and the charge in Ah."""
        pack = self.agent.sensors.supply
        self.out['battery'].publish(BatteryState(
            header=header(d['time'], self.frame), voltage=float(d['voltage']), current=-float(d['current']), percentage=float(d['charge']),
            charge=float(d['charge'] * pack.capacity), capacity=float(pack.capacity), design_capacity=float(pack.capacity), temperature=float('nan'),
            present=True, power_supply_status=BatteryState.POWER_SUPPLY_STATUS_DISCHARGING, power_supply_technology=BatteryState.POWER_SUPPLY_TECHNOLOGY_LION))

    def _sidescan(self, d, s):
        r = d['ranges']
        self.out['sidescan'].publish(SideScan(header=header(d['time'], self.frame), altitude=float(d['altitude']), cell=float(r[1] - r[0]),
                                              port=array('f', d['port'].tobytes()), starboard=array('f', d['starboard'].tobytes())))
        self.lines.append(d)
        if self.out['sidescan/image'].get_subscription_count():  # the newest line at the top
            self.out['sidescan/image'].publish(picture(waterfall(list(self.lines)), d['time'], self.frame))

    def _imaging_sonar(self, d, s):
        frame, r = f'{self.name}/imaging_sonar', d['ranges']
        self.out['imaging_sonar'].publish(SonarEcho(header=header(d['time'], frame), cell=float(r[1] - r[0]), angle=(-d['angles']).tolist(),
                                                    echo=array('f', np.ascontiguousarray(d['echo'], np.float32).tobytes())))
        if self.out['imaging_sonar/image'].get_subscription_count():
            self.out['imaging_sonar/image'].publish(picture(as_fan(d), d['time'], frame))
