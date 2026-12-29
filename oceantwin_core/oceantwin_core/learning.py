"""Environments for reinforcement learning with the interface of Gymnasium (pip install gymnasium).

    import gymnasium
    import oceantwin_core.learning        # tells Gymnasium the names
    env = gymnasium.make('oceantwin/Reach-v0', model='otter')
    observation, info = env.reset(seed=1)
    observation, reward, terminated, truncated, info = env.step(env.action_space.sample())

The vehicle, the sea, the sensors and the structures are those of all other parts of the program. Every reset builds the scenario
again with a new sea. The same seed gives the same episode.

oceantwin/Reach-v0   go to a point at a random place, reward for coming closer
oceantwin/Hold-v0    stay at a point although current, wind and waves push

For your own task write a class from OceanEnv and change setup, observe, reward and finished:

    class Quiet(Hold):
        def reward(self, action):
            return super().reward(action) - 0.1 * abs(self.agent.sim.nu[5])

The observation of a task is a vector of numbers near or below 1:
    3  way to the goal in body axes over the largest distance at the start, forward, right and down
    3  its direction, short when the goal is near
    6  surge, sway and heave over the usual speed of the vehicle, and roll, pitch and yaw rate in rad/s
    3  the vertical in body axes, (0, 0, 1) for a level vehicle
    n  the last action
    m  with rays: m, distances around the vehicle to walls, shallow water and other vehicles over the reach, 1 without a hit
It is the truth, or with navigation: sensors in the scenario the estimate from the sensors.
"""
from copy import deepcopy
from math import pi

import numpy as np

try:
    import gymnasium
except ImportError as e:
    raise ImportError('learning.py needs Gymnasium: pip install gymnasium') from e

from .contact import between
from .scenario import Result, build_scenario, load_scenario, start_logs, write_logs
from .world import Solids


def command_range(vehicle):
    """Smallest and largest command of every actuator, in the units of vehicle.command_names."""
    v = vehicle
    if v.kind == 'platform':
        raise ValueError(f'{v.name} is a platform without actuators, there is nothing to learn for it')
    if v.kind == 'rov':
        high = min(-v.curve.min_force, v.curve.max_force) * np.asarray(v.share, float)
        return -high, high
    if v.kind == 'auv':
        return np.array([-v.max_angle, -v.max_angle, 0.0]), np.array([v.max_angle, v.max_angle, v.max_rpm])
    if v.kind == 'plane':
        return np.array([-v.max_angle, -v.max_angle, 0.0]), np.array([v.max_angle, v.max_angle, 1.0])
    if v.kind == 'snake':
        return -v.limit, v.limit
    if v.kind == 'drone':
        return np.zeros(v.count), np.full(v.count, v.max_speed)
    if v.kind == 'usv':
        return np.array([v.n_min, v.n_min]), np.array([v.n_max, v.n_max])
    if hasattr(v, 'max_rudder'):
        return np.array([-v.max_rudder, 0.0]), np.array([v.max_rudder, v.max_rpm])
    if v.command_names[-1] == 'rudder_rad':
        high = np.append(v.max_rpm, v.largest)
        return -high, high
    high = np.concatenate([v.max_rpm, np.full(int(v.azimuth.sum()), pi)])
    return -high, high


class OceanEnv(gymnasium.Env):
    """One vehicle of a scenario gets its commands from outside. All others keep their autopilots."""

    metadata = {'render_modes': []}

    def __init__(self, scenario, learner=None, action='actuators', period=0.1, duration=60.0, rays=0, reach=50.0, record=False):
        """scenario: name, file or dictionary. learner: name of the vehicle, the first one without it.
        action: 'actuators' for one number for each actuator, or 'velocity' for speeds that the autopilot then holds: surge and yaw rate,
        for an AUV or an aircraft surge, heave and yaw rate, for an ROV, a drone or a robot with joints surge, sway, heave and yaw rate. All
        between -1 and 1.
        period: time in s between two actions. rays: number of distances in the observation, up to reach in m.
        record: keep the time histories, so that result() works."""
        if action not in ('actuators', 'velocity'):
            raise ValueError(f"action must be 'actuators' or 'velocity', not {action!r}")
        self.cfg = deepcopy(scenario) if isinstance(scenario, dict) else load_scenario(scenario)
        self.cfg['duration'] = float(duration)
        names = [v.get('name', v.get('model')) for v in self.cfg.get('vehicles') or ()]
        if not names or learner is not None and learner not in names:
            raise ValueError(f'no vehicle {learner!r} in the scenario. It has {names}')
        self.learner, self.action, self.period, self.duration = learner or names[0], action, float(period), float(duration)
        self.rays, self.reach, self.record = int(rays), float(reach), record
        dt = self.cfg.get('dt', 0.02)
        self.steps = max(1, round(self.period / dt))
        self._build(0)
        v = self.agent.sim.vehicle
        control = v.cfg.get('control', {})
        self.low, self.high = command_range(v)
        self.speed = float(control.get('cruise_speed', 0.4))
        turn = float(control.get('max_yaw_rate', 0.3))
        hover, forward = np.array([self.speed, self.speed, 0.5 * self.speed, turn]), np.array([self.speed, 0.2 * self.speed, turn])
        self.full = {'rov': hover, 'snake': hover, 'drone': np.minimum(hover, [np.inf, np.inf, 2.0, np.inf]), 'auv': forward, 'plane': np.array([self.speed, 0.1 * self.speed, turn])}.get(v.kind, np.array([self.speed, turn]))
        n = self.low.size if action == 'actuators' else self.full.size
        self.action_space = gymnasium.spaces.Box(-1.0, 1.0, (n,), np.float32)
        self.last = np.zeros(n)
        self.start()
        self.observation_space = gymnasium.spaces.Box(-10.0, 10.0, self._see().shape, np.float32)

    # What a task can change
    def setup(self, cfg):
        """Change the scenario before each episode, for example the wind. self.np_random is the generator of random numbers."""

    def start(self):
        """Called when the vehicles stand in the water at the beginning of an episode."""

    def observe(self):
        """List of numbers or arrays that the learner sees."""
        raise NotImplementedError

    def reward(self, action):
        raise NotImplementedError

    def finished(self):
        """True ends the episode. A hit and a capsized boat end it in any case."""
        return False

    # The interface of Gymnasium
    def reset(self, *, seed=None, options=None):
        super().reset(seed=seed)
        self._build(int(self.np_random.integers(2 ** 31 - 1)))
        self.last = np.zeros(self.action_space.shape)
        self.start()
        return self._see(), self.info()

    def step(self, action):
        action = np.clip(np.asarray(action, float).reshape(self.action_space.shape), -1.0, 1.0)
        if not np.isfinite(action).all():
            raise ValueError(f'the action must have finite numbers, got {action}')
        agent, dt = self.agent, self.agent.sim.dt
        if self.action == 'actuators':
            agent.manual = self.command(action)
        else:
            agent.pilot.set_velocity(*self._velocity(action))
        for _ in range(self.steps):
            for s in self.swarms:
                s.step(self.count * dt, self.count)
            for name, a in self.agents.items():
                if self.logs is not None and self.count % self.every == 0:
                    write_logs(self.logs[name], a)
                a.step(self.agents)
            between([(n, a.sim) for n, a in self.agents.items()])
            self.count += 1
        self.last = action
        reward, done = float(self.reward(action)), bool(self.finished())
        info = self.info()
        failed = info['hit'] or info['capsized']
        if failed:
            reward -= self.penalty
        return self._see(), reward, done or failed, self.count * dt >= self.duration - 1e-9, info

    penalty = 20.0  # for a hit or a capsized boat

    def info(self):
        sim = self.agent.sim
        return {'time': sim.t, 'hit': bool(sim.contact is not None and sim.contact.log), 'capsized': sim.capsized is not None}

    def command(self, action):
        """Commands of the actuators for an action between -1 and 1. An action of 0 is no thrust, but half speed for a propeller that
        turns in one direction only."""
        both = self.low < 0.0
        return np.where(both, np.where(action < 0.0, -action * self.low, action * self.high), self.low + 0.5 * (action + 1.0) * (self.high - self.low))

    def result(self):
        """The episode so far as a Result: time histories, metrics, save, and view.export_html for a film in the browser."""
        if self.logs is None:
            raise ValueError('record=True keeps the time histories')
        return Result(self.cfg_now, self.agents, self.logs, self.world, self.swarms)

    def distances(self):
        """Range of every ray around the vehicle over the reach, clockwise from the bow. 1 without a hit."""
        sim = self.agent.sim
        a = 2.0 * pi * np.arange(self.rays) / self.rays + sim.euler[2]
        d = np.column_stack([np.cos(a), np.sin(a), np.zeros(self.rays)])
        p = np.array([*sim.position[:2], max(sim.position[2], 0.3)])
        other = [x.sim for x in self.agents.values() if x is not self.agent and (x.sim.vehicle.on_surface or not sim.vehicle.on_surface)]
        others = Solids.of_vehicles(other)
        if other and sim.vehicle.on_surface:
            others.half[:, 2] += 5.0  # waves lift one boat and lower the other, and they still see each other
        world = sim.ocean.world if sim.ocean.world is not None else self.world
        if world is None:
            return np.minimum(others.cast(p, d, self.reach) / self.reach, 1.0)
        return np.minimum(world.cast(p, d, self.reach, others) / self.reach, 1.0)

    def _velocity(self, a):
        v = a * self.full
        return {4: lambda: v, 3: lambda: (v[0], 0.0, v[1], v[2]), 2: lambda: (v[0], 0.0, 0.0, v[1])}[v.size]()

    def _build(self, seed):
        self.cfg_now = deepcopy(self.cfg)
        self.setup(self.cfg_now)
        self.world, self.agents, self.swarms = build_scenario(self.cfg_now, seed)
        self.agent, self.count = self.agents[self.learner], 0
        if self.agent.moved:
            raise ValueError(f'{self.learner} has a track, so nobody can steer it')
        self.logs = start_logs(self.agents) if self.record else None
        self.every = max(1, round(0.1 / self.agent.sim.dt))

    def _see(self):
        parts = [np.atleast_1d(np.asarray(x, float)) for x in self.observe()]
        if self.rays:
            parts.append(self.distances())
        return np.clip(np.concatenate(parts), -10.0, 10.0).astype(np.float32)


SEA = {'current': {'speed': 0.2, 'direction_to': 90}, 'wind': {'speed': 4, 'direction_from': 250, 'gust': 'natural'},
       'waves': {'hs': 0.2, 'tp': 3.0, 'direction_from': 250}}


class Reach(OceanEnv):
    """Go to a point. The episode ends there, with a reward of 20."""

    def __init__(self, model='otter', scenario=None, distance=None, tolerance=None, effort=0.05, duration=None, **options):
        """scenario: without it the vehicle is alone in an open sea with a little current, wind and waves.
        distance: smallest and largest distance of the goal at the start in m. Without it 10 to 40 m, and for a vehicle that needs much room
        to turn 2 to 4 times the radius of its turn. tolerance: distance in m that counts as reached. Without it the radius at which the
        autopilot takes a waypoint as reached, or the length of the vehicle, at least 1 m. effort: cost of a full command in each step.
        duration: s. Without it 60, or 1.5 times the time for half a circle and the way at the usual speed when the vehicle turns wide."""
        self.distance = None if distance is None else (float(distance[0]), float(distance[1]))
        self.tolerance, self.effort, self.suited = tolerance, float(effort), duration is not None
        self.goal = np.zeros(3)
        if scenario is None:
            scenario = {'name': 'learning', 'ocean': deepcopy(SEA), 'vehicles': [{'name': 'learner', 'model': model}]}
        super().__init__(scenario, duration=60.0 if duration is None else duration, **options)

    def start(self):
        sim = self.agent.sim
        control = sim.vehicle.cfg.get('control', {})
        self.scale = float(control.get('cruise_speed', 0.4))
        self.near = float(self.tolerance or control.get('acceptance_radius') or max(1.0, sim.vehicle.size[0]))
        turn = control.get('loiter_radius', 0.0) if self.agent.kind == 'plane' else self.scale / float(control.get('max_yaw_rate', 0.3))  # m, radius
        if self.distance is None:
            self.distance = max(10.0, 2.0 * turn), max(40.0, 4.0 * turn)
        if not self.suited:
            self.suited = True
            if turn > 6.0:
                self.duration = max(60.0, round(1.5 * (pi * turn + self.distance[1]) / self.scale))
                self.cfg['duration'] = self.duration
        for _ in range(200):
            r, a = self.np_random.uniform(*self.distance), self.np_random.uniform(-pi, pi)
            goal = sim.position + np.array([r * np.cos(a), r * np.sin(a), 0.0])
            if not sim.vehicle.on_surface:
                goal[2] = goal[2] + self.np_random.uniform(-0.2, 0.2) * r
                goal[2] = min(goal[2], -20.0 if self.agent.kind == 'plane' else -5.0) if sim.vehicle.airborne else max(goal[2], 1.0)
            if self._free(goal):
                break
        else:
            raise ValueError(f'no free place for a goal at {self.distance} m from the start')
        self.goal = goal
        self.agent._mission({'type': 'go_to', 'point': goal.tolist()})
        self.away = self._away()

    def _free(self, p):
        world, size = self.world, self.agent.sim.vehicle.size
        if world is None:
            return True
        clear = max(self.near, size[0])
        return -world.height(p[0], p[1]) > p[2] + size[2] and float(world.clearance(np.array([p[0], p[1], max(p[2], 0.3)]))[0]) > clear

    def _away(self):
        d = self.goal - self.agent.sim.position
        return float(np.hypot(d[0], d[1]) if self.agent.sim.vehicle.on_surface else np.linalg.norm(d))

    def observe(self):
        s = self.agent.state
        way = self.goal - s.position
        if self.agent.sim.vehicle.on_surface:
            way[2] = 0.0
        way = s.R.T @ way
        nu = np.array(s.nu, float)
        nu[:3] /= self.scale
        return [way / self.distance[1] if self.distance[1] else way, way / (np.linalg.norm(way) + self.near), nu, s.R[2], self.last]

    def reward(self, action):
        before, self.away = self.away, self._away()
        return (before - self.away) / (self.scale * self.period) - self.effort * float(np.mean(np.square(action))) + 20.0 * self.finished()

    def finished(self):
        return self.away < self.near

    def info(self):
        return {**super().info(), 'distance': self._away(), 'success': self._away() < self.near}


class Hold(Reach):
    """Stay at the place of the start. The reward of a step is 1 at the point, and 0.5 at the distance tolerance."""

    def __init__(self, model='bluerov2_heavy', scenario=None, distance=(0.0, 3.0), **options):
        super().__init__(model, scenario, distance, **options)

    def reward(self, action):
        self.away = self._away()
        return 1.0 / (1.0 + (self.away / self.near) ** 2) - self.effort * float(np.mean(np.square(action)))

    def finished(self):
        return False


def register():
    """Tell Gymnasium the names. This happens when the module is imported."""
    for name in ('Reach', 'Hold'):
        if f'oceantwin/{name}-v0' not in gymnasium.registry:
            gymnasium.register(id=f'oceantwin/{name}-v0', entry_point=f'{__name__}:{name}')


register()
