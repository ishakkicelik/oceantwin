"""ROS 2 node that runs a scenario: vehicles, sensors, sea, swarms and digital twins.

The simulated time goes out on /clock. When another program is the master of the time, for example
Gazebo, start the node with use_sim_time:=true. Then it follows /clock.
"""
import threading
import time
from collections import deque

import rclpy
from nav_msgs.msg import OccupancyGrid
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import QoSProfile
from rosgraph_msgs.msg import Clock
from std_srvs.srv import SetBool, Trigger
from geometry_msgs.msg import TransformStamped
from tf2_msgs.msg import TFMessage
from visualization_msgs.msg import Marker, MarkerArray

from oceantwin_core.contact import between
from oceantwin_core.scenario import build_scenario, load_scenario
from oceantwin_core.team import Team

from .convert import MAP, header, quaternion, stamp, world_vector
from .vehicle import LATCHED, VehicleInterface

BEHIND = 0.25  # s, more delay than this is given up, so the simulation runs slower than the clock


class SimulatorNode(Node):
    def __init__(self):
        super().__init__('oceantwin')
        value = {n: self.declare_parameter(n, d).value for n, d in (
            ('scenario', 'rov_inspection'),    # name of a built-in scenario or a YAML file
            ('real_time_factor', 1.0),         # 2.0 is twice as fast as real time, 0.0 as fast as possible
            ('seed', -1),                      # -1 takes the seed of the scenario
            ('state_rate', 20.0),              # Hz, odometry, TF and status
            ('true_tf', False),                # TF from the true position instead of the navigation
            ('origin', [0.0, 0.0, 0.0]),       # latitude, longitude, height of (0, 0) for GNSS, zero: from the map
            ('sea_rate', 5.0),                 # Hz, water surface for RViz, 0.0 switches it off
            ('sea_size', 120.0),               # m
            ('chart_draft', 1.0),              # m, water that is not deeper than this is closed on /chart
            ('lead', 0.06))}                   # s, only with use_sim_time: how far the node runs ahead of /clock
        self.value = value
        self.follows = self.get_parameter('use_sim_time').value
        self.cfg = load_scenario(value['scenario'])
        self.dt = self.cfg.get('dt', 0.02)
        self.queue, self.paused = deque(), False
        self.every = max(1, round(1.0 / (value['state_rate'] * self.dt)))
        self.sea_every = round(1.0 / (value['sea_rate'] * self.dt)) if value['sea_rate'] > 0 else 0
        self.clock = None if self.follows else self.create_publisher(Clock, '/clock', 10)
        self.tf = self.create_publisher(TFMessage, '/tf', 100)
        self.tf_static = self.create_publisher(TFMessage, '/tf_static', LATCHED)
        self.sea = self.create_publisher(Marker, '~/sea', 1)
        self.scene = self.create_publisher(MarkerArray, '~/scene', LATCHED)
        self.things = self.create_publisher(MarkerArray, '~/objects', 1)  # loose objects, see gripper.py
        self.chart = self.create_publisher(OccupancyGrid, '/chart', LATCHED)
        self.true_poses = self.create_publisher(TFMessage, '~/true_poses', QoSProfile(depth=1))
        try:  # only for the sea in Gazebo
            from ros_gz_interfaces.msg import Float32Array
            self.wakes, self.wake_type = self.create_publisher(Float32Array, '~/wakes', QoSProfile(depth=1)), Float32Array
        except ImportError:
            self.wakes = None
        self.vehicles = {}
        self.build()
        self.create_service(SetBool, '~/pause', self._pause)
        self.create_service(Trigger, '~/reset', self._reset)
        self.get_logger().info(f"{self.cfg.get('name')}: {len(self.agents)} vehicles, {', '.join(self.agents)}")

    def build(self):
        seed = self.value['seed']
        self.world, self.agents, self.swarms = build_scenario(self.cfg, None if seed < 0 else seed)
        self.objects = next((a.objects for a in self.agents.values() if a.objects), None) or {}
        self.hits = {}  # contacts of every vehicle that the log has already told
        self.step_count, self.offset = 0, 0.0
        members = {a.name for s in self.swarms if not isinstance(s, Team) for a in s.agents}
        if self.vehicles:  # after a reset the topics stay
            for name, v in self.vehicles.items():
                v.attach(self.agents[name])
        else:
            origin, ground = self.value['origin'], self.world.terrain if self.world is not None else None
            if not any(origin[:2]) and ground is not None and ground.place:  # a measured map knows where it is
                origin = [*ground.place, origin[2]]
            self.vehicles = {n: VehicleInterface(self, n, a, origin, n in members) for n, a in self.agents.items()}
            from .scene import chart, static_scene
            self.scene.publish(static_scene(self.world))
            if self.world is not None and not self.world.empty:
                self.chart.publish(chart(self.world, self.value['chart_draft']))
            self.tf_static.publish(TFMessage(transforms=[t for v in self.vehicles.values() for t in v.static_transforms()]))
        self.lead = self.agents.get((self.cfg.get('view') or {}).get('focus')) or next(iter(self.agents.values()))

    def _pause(self, request, response):
        self.paused = request.data
        response.success, response.message = True, 'paused' if request.data else 'running'
        return response

    def _reset(self, request, response):
        self.queue.append(self.build)
        response.success, response.message = True, 'the scenario starts again'
        return response

    @property
    def t(self):
        return self.offset + self.step_count * self.dt

    def step(self):
        """One time step of all vehicles, and everything that has to be published after it."""
        while self.queue:
            self.queue.popleft()()
        k = self.step_count
        for s in self.swarms:
            s.step(k * self.dt, k)
        for v in self.vehicles.values():
            v.before_step()
            over = v.agent.sim.capsized
            v.agent.step(self.agents)
            if over is None and v.agent.sim.capsized is not None:
                self.get_logger().error(f'{v.name} capsized at t = {v.agent.sim.capsized:.1f} s, from now on it only drifts')
        between([(n, a.sim) for n, a in self.agents.items()])
        for n, a in self.agents.items():
            log = [] if a.sim.contact is None else a.sim.contact.log
            for c in log[self.hits.get(n, 0):]:
                self.get_logger().warning(f"{n} touched {c['with']} with {c['speed']:.2f} m/s at t = {c['start']:.1f} s")
            self.hits[n] = len(log)
        self.step_count += 1
        t = self.step_count * self.dt
        if self.clock is not None:
            self.clock.publish(Clock(clock=stamp(t)))
        for v in self.vehicles.values():
            v.publish_sensors()
            v.publish_boxes([(n, a.sim) for n, a in self.agents.items() if a is not v.agent])
        if k % self.every == 0:
            self.publish_state()
        self.publish_true_poses()
        if self.wakes is not None and k % 2 == 0 and self.wakes.get_subscription_count():
            from oceantwin_core.gazebo import deck_values, wake_values
            self.wakes.publish(self.wake_type(data=wake_values(self.agents.values()) + deck_values(self.agents.values())))
        if self.sea_every and k % self.sea_every == 0 and self.sea.get_subscription_count():
            from .scene import sea
            self.sea.publish(sea(self.lead.sim.ocean, self.lead.sim.position, t, self.value['sea_size']))

    def publish_true_poses(self):
        if self.true_poses.get_subscription_count():
            self.true_poses.publish(TFMessage(transforms=[v.transforms(True)[0] for v in self.vehicles.values()] + self.object_poses()
                                                 + [t for v in self.vehicles.values() if v.agent.sim.vehicle.joints
                                                    for t in v.link_poses(v.agent.sim.position, v.agent.sim.R, f'{v.name}_link_')]
                                                 + [t for v in self.vehicles.values() if v.agent.kind == 'platform' for t in v.part_poses(f'{v.name}_')]))

    def object_poses(self):
        out = []
        for name, o in self.objects.items():
            m = TransformStamped(header=header(self.t, MAP), child_frame_id=name)
            m.transform.translation, m.transform.rotation = world_vector(o.position), quaternion(o.R)
            out.append(m)
        return out

    def publish_state(self):
        for v in self.vehicles.values():
            v.publish_state()
            if v.plans is not None and v.plans.get_subscription_count():
                v.show_plans()
        if self.objects and self.things.get_subscription_count():
            from .scene import objects
            self.things.publish(objects(self.objects.values(), self.t))
        true = self.value['true_tf']
        self.tf.publish(TFMessage(transforms=[t for v in self.vehicles.values() for t in v.transforms(true)]))

    def run(self):
        """Keep the simulation in step with the wall clock or with /clock."""
        factor, wall, start, warned, told = self.value['real_time_factor'], time.perf_counter(), 0.0, -1e9, -1e9
        while rclpy.ok():
            if self.follows:
                # Gazebo needs the next poses before it draws a picture, so the node is a little ahead.
                now = self.get_clock().now().nanoseconds * 1e-9
                target = now + self.value['lead'] if now > 0.0 else 0.0
                if now <= 0.0 and time.perf_counter() - told > 0.2:  # Gazebo waits for the first poses
                    told = time.perf_counter()
                    self.publish_true_poses()
                if target + 1.0 < self.t:  # Gazebo was reset
                    self.build()
            elif self.paused or not factor:
                target = self.t + (0.0 if self.paused else self.dt)
            else:
                target = start + factor * (time.perf_counter() - wall)
            late = target - self.t
            if self.paused or late < self.dt:
                while self.queue and self.paused:
                    self.queue.popleft()()
                time.sleep(0.02 if self.paused else 0.001 if self.follows else min(0.005, max(0.0, (self.dt - late) / (factor or 1.0))))
                if self.paused:
                    wall, start = time.perf_counter(), self.t
                continue
            self.step()
            if not self.follows and factor and late > BEHIND:
                wall, start = time.perf_counter(), self.t
                if wall - warned > 10.0:
                    warned = wall
                    self.get_logger().warning('the computer is too slow for this real_time_factor, the clock runs slower')


def main():
    rclpy.init()
    node = SimulatorNode()
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    thread = threading.Thread(target=executor.spin, daemon=True)
    thread.start()
    try:
        node.run()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        executor.shutdown()
        thread.join(2.0)
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
