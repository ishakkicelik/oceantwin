"""Missions of a drone or an aircraft and a boat that work together.

    vehicles:
      - name: boat
        model: survey_usv
        pad: {at: [-3.0, 0, -1.9], size: [2.2, 2.2]}
        mission: {type: assist, of: drone, points: [[200, 0, 0]], distance: 12}
      - name: drone
        model: x500
        deck: boat
        mission: {type: scout, home: boat, look_for: [person], corner: [60, -40], length: 100, width: 80, spacing: 25, height: 30}
    objects:
      - {name: person, type: person, at: [120, 10, 0]}
    teams:
      - members: [boat, drone]

The drone waits, takes off from the deck, and flies lanes over the area. Its camera looks straight down. When it sees one of the objects it
stays above it and tells the place by radio. The boat hears it, leaves its route and goes there. When the boat has arrived, or when the
battery is low, the drone flies back and lands on the deck. It knows the deck from the reports of the boat, and near the deck also from its
camera, which sees a marker on it.

An aircraft with wings has no home: after it has found something it circles there and goes on telling the place.

The picture is not analyzed. An object that is in the picture is found with the given probability at every look, and a real detector has to
show its own numbers. Fields of view, probability and errors are assumptions, and all of them are entries.
"""
from math import cos, hypot, radians

import numpy as np

from .entries import arguments, dice
from .frames import rotation_from_euler
from .trajectories import lawnmower

FALL = 3.0  # s, a deck report that is older counts as lost


class Eye:
    """Camera that looks straight down, kept level by a gimbal."""

    def __init__(self, seed, fov_deg: tuple = (60.0, 45.0), probability: float = 0.3, interval: float = 0.5, angle_error_deg: float = 1.0,
                 max_height: float = 120.0):
        """fov_deg: across the flight and along it. probability: chance to find an object in one picture. interval in s. angle_error_deg:
        error of the direction to the object, from camera and attitude together. max_height in m, above it the object is too small."""
        if not 0.0 < probability <= 1.0 or interval <= 0.0 or not all(0.0 < f < 170.0 for f in fov_deg):
            raise ValueError('camera of a scout: probability must be above 0 and up to 1, interval above 0, fov_deg between 0 and 170')
        self.half = np.tan(0.5 * np.radians(fov_deg))
        self.probability, self.interval, self.error, self.most = probability, interval, radians(angle_error_deg), max_height
        self.rng, self.next, self.looks = dice(seed, 61), 0.0, 0

    def look(self, sim, state, objects, names):
        """The first of the objects that this picture shows: name and measured place, or None."""
        if sim.t < self.next:
            return None
        self.next = sim.t + self.interval
        yaw = sim.euler[2]
        for name in names:
            o = objects[name]
            w = o.position - sim.position
            if not 0.0 < w[2] <= self.most or o.position[2] - o.half > 0.3 - float(sim.ocean.elevation(*o.position[:2], sim.t)):
                continue  # too far away, or under water
            along, across = w[0] * cos(yaw) + w[1] * np.sin(yaw), -w[0] * np.sin(yaw) + w[1] * cos(yaw)
            if abs(across) > w[2] * self.half[0] or abs(along) > w[2] * self.half[1]:
                continue
            self.looks += 1
            if self.rng.random() < self.probability:
                noise = self.error * w[2] * self.rng.standard_normal(2)
                height = max(-state.position[2], 0.5)
                return name, np.array([*(state.position[:2] + (w[:2] + noise) * height / w[2]), 0.0])
        return None


class Scout:
    """The mission of the drone: search, watch, return, land."""

    def __init__(self, agent, objects, seed, corner: tuple, length: float, width: float, spacing: float, height: float, heading: float = 0.0,
                 home: str = None, look_for: tuple = (), wait: float = 5.0, watch: float = 600.0, reserve: float = 0.3, camera: dict = None,
                 watch_height: float = None):
        """corner, length, width, spacing and heading (deg) of the lanes as for the mission survey, height in m above the water. wait: s before the
        start. watch: longest time over the object in s. reserve: share of the battery at which the drone goes home. watch_height in m."""
        self.agent, self.home, self.seed = agent, home, seed
        self.names = [look_for] if isinstance(look_for, str) else list(look_for)
        self.objects = objects or {}
        lost = [n for n in self.names if n not in self.objects]
        if lost:
            raise ValueError(f"{agent.name}: the mission scout looks for '{lost[0]}', but the scenario has no object with this name")
        if height <= 5.0:
            raise ValueError(f'{agent.name}: the height of the mission scout must be above 5 m')
        self.wing = agent.kind == 'plane'
        if agent.kind not in ('plane', 'drone'):
            raise ValueError(f'{agent.name}: the mission scout is for drones and aircraft')
        if self.wing and home is not None:
            raise ValueError(f'{agent.name}: an aircraft with wings cannot land on a boat, so its mission scout has no home')
        self.lanes = [np.array(p) for p in lawnmower(tuple(corner), length, width, spacing, -height, radians(heading))]
        if self.wing:  # it cannot turn from one lane into the next one, so it leaves lanes out and comes back to them
            pairs = [self.lanes[k:k + 2] for k in range(0, len(self.lanes), 2)]
            jump = min(max(1, int(np.ceil(2.0 * agent.pilot.cfg['loiter_radius'] / spacing))), (len(pairs) + 1) // 2)
            order = [i for k in range(jump) for i in range(k, len(pairs), jump)]
            pairs = [sorted(pairs[i], key=lambda p: tuple(np.round(p, 6))) for i in order]
            self.lanes = [p for k, pair in enumerate(pairs) for p in (pair if k % 2 == 0 else pair[::-1])]
        self.height, self.watch_height = height, watch_height or (height if self.wing else min(height, 15.0))
        self.eye = Eye(seed, **arguments(Eye, camera or {}, f'the camera of {agent.name}', hidden=('seed',)))
        self.wait, self.watch, self.reserve = wait, watch, reserve
        self.speed = None
        self.doing, self.since = ('search', 0.0) if self.wing else ('ready', 0.0)
        self.found, self.finished, self.failed = None, False, False
        self.events, self.landing, self.bias, self.seen = {}, None, np.zeros(3), False
        self.rng, self.start = dice(seed, 62), None
        self.velocity = np.zeros(2)

    def route(self, start):
        return np.array([start, *self.lanes], float)

    def _go(self, doing, t):
        self.doing, self.since = doing, t
        self.events.setdefault(doing, t)

    def update(self, pilot, state, sim):
        """Once in every period of the autopilot."""
        t, home = sim.t, None if self.home is None else self.agent.heard.get(self.home)
        if self.start is None:
            self.start = state.position.copy()
            if self.wing:
                pilot.follow(self.lanes, self.speed)
                self.events['search'] = t
        self._deck(pilot, state, sim, home)
        if self.names and self.doing in ('search', 'watch'):
            seen = self.eye.look(sim, state, self.objects, self.names)
            if seen is not None:
                self._note(seen, t)
        supply = self.agent.sensors.supply
        low = supply is not None and supply.charge < self.reserve
        if self.doing == 'ready':
            if t >= self.wait and (self.home is None or home is not None):
                pilot.take_off(3.0)
                self._go('take_off', t)
            else:
                pilot.stop()
        elif self.doing == 'take_off' and pilot.status.finished:
            pilot.follow(self.lanes, self.speed)
            self._go('search', t)
        elif self.doing == 'search':
            if self.found is not None:
                self._over(pilot, state)
                self._go('watch', t)
            elif low or pilot.status.finished and t > self.since + 1.0:
                self._back(pilot, t)
        elif self.doing == 'watch':
            if hypot(*(self.found['position'] - self.goal)[:2]) > (30.0 if self.wing else 2.0):
                self._over(pilot, state)
            if low or t > self.since + self.watch or home is not None and home.doing == 'there':
                self._back(pilot, t)
        elif self.doing == 'return':
            place = pilot.deck[0] if pilot.deck is not None else self.start
            if hypot(*(state.position - place)[:2]) < 5.0 and (self.home is not None or pilot.status.finished):
                if self.home is None:
                    pilot.land()
                self._go('land', t)
        elif self.doing == 'land' and pilot.status.finished:
            self._go('landed', t)
            self.finished = True
            self._judge(pilot, sim)

    def _judge(self, pilot, sim):
        """How the drone came down, from the true motion."""
        out = {'speed_m_s': float(sim.contact.log[-1]['speed']) if sim.contact is not None and sim.contact.log else None, 'tries': pilot.tries}
        if self.agent.carrier is not None:
            place, _, R = self.agent.carrier.pad.state()
            q = R.T @ (sim.position - place)
            out.update(offset_m=hypot(q[0], q[1]), deck_tilt_deg=float(np.degrees(np.arccos(min(R[2, 2], 1.0)))))
        self.landing = out

    def _over(self, pilot, state):
        """Go to the place of the object and look at it from there."""
        self.goal = self.found['position'].copy()
        pilot.go_to([*self.goal[:2], -self.watch_height])

    def _back(self, pilot, t):
        if self.wing:
            if self.doing != 'watch':
                self.finished = True
            return
        self._go('return', t)
        pilot.speed = self.speed or pilot.speed
        if self.home is None:
            pilot.go_to([*self.start[:2], self.start[2] - 5.0])
        else:
            pilot.land()

    def _note(self, seen, t):
        """Join the sightings of a drifting object: place and slow velocity."""
        name, place = seen
        if self.found is None or self.found['object'] != name:
            self.events.setdefault('found', t)
            self.found = {'object': name, 'time': t, 'position': place, 'velocity': np.zeros(3), 'first': place.copy()}
            return
        f = self.found
        dt = t - f['time']
        guess = f['position'] + dt * f['velocity']
        f['velocity'] = f['velocity'] + 0.05 * (place - guess) / max(dt, 0.5)
        f['position'], f['time'] = guess + 0.3 * (place - guess), t

    def _deck(self, pilot, state, sim, home):
        """What the drone knows about the deck: the last report, moved on to the present, and the marker that its camera sees."""
        if self.home is None:
            pilot.deck, pilot.ground = None, float(min(sim.ocean.depth_at(*state.position[:2]), 0.0))
            return
        carrier = self.agent.carrier
        if home is None or carrier is None:
            return
        age = sim.t - home.time
        R = rotation_from_euler(*home.euler) if age > FALL else rotation_from_euler(*(home.euler + np.array([home.rates[0], home.rates[1], home.rates[2]]) * age))
        nu = np.concatenate([R.T @ home.velocity, home.rates])
        place, velocity, _ = carrier.pad.state(home.position + home.velocity * min(age, FALL), R, nu)
        self.seen = False
        true, _, turn = carrier.pad.state()
        w = true - sim.position
        far = float(np.linalg.norm(w))
        # The marker is in the picture up to 15 m away and 50 degrees from straight down
        if far < 15.0 and w[2] > 0.64 * far or self.doing in ('ready', 'take_off') and far < 2.0:
            self.seen = True
            measured = state.R @ (sim.R.T @ w) + (0.005 + 0.01 * far) * self.rng.standard_normal(3)
            self.bias = self.bias + 0.25 * (state.position + measured - place - self.bias)
        pilot.deck = (place + self.bias, velocity, R, self.seen or age < FALL and self.agent.navigation is None)

    def metrics(self):
        names = {'take_off': 'take_off_s', 'found': 'found_s', 'return': 'return_s', 'landed': 'landed_s'}
        out = {names[k]: float(v) for k, v in self.events.items() if k in names}
        if self.landing is not None:
            out['landing'] = dict(self.landing)
            if self.agent.carrier is not None:  # it can still slide off the deck
                out['landing']['stays'] = bool(self.agent.carrier.pad.below(self.agent.sim.position[None])[1][0]) and self.agent.sim.capsized is None
        return out


class Assist:
    """The mission of the boat: follow a route, and go to the place that another vehicle reports."""

    def __init__(self, agent, of: str, points: tuple = (), distance: float = 10.0, speed: float = None):
        """of: name of the vehicle that searches. points: route until it reports something. distance: m from the place at which the boat begins to stop."""
        if not agent.sim.vehicle.on_surface:
            raise ValueError(f'{agent.name}: the mission assist is for boats and ships')
        self.agent, self.of, self.points, self.distance, self.speed = agent, of, [np.array([*p[:2], 0.0], float) for p in points], distance, speed
        self.goal, self.doing, self.finished, self.failed, self.events, self.found = None, 'route', False, False, {}, None
        self.begun, self.asked = False, 0.0

    def route(self, start):
        return np.array([start, *(self.points or [start])], float)

    def update(self, pilot, state, sim):
        if not self.begun:
            self.begun = True
            pilot.follow(self.points, self.speed) if self.points else pilot.hold()
        told = self.agent.heard.get(self.of)
        place = None if told is None or told.found is None else told.found['position']
        if place is None:
            return
        self.events.setdefault('told', sim.t)
        way = place[:2] - state.position[:2]
        far = hypot(*way)
        near = far < self.distance or pilot.status.finished and far < self.distance + 0.5 * sim.vehicle.size[0]
        past = self.doing == 'help' and pilot.status.finished and not near and sim.t > self.asked + 2.0  # the way is done, but the boat passed at a distance
        if self.doing != 'there' and (self.goal is None or past or hypot(*(place[:2] - self.goal)) > 0.5 * self.distance + 0.05 * far):
            self.asked = sim.t
            self.goal, self.doing = place[:2].copy(), 'help'
            if far > self.distance:
                pilot.go_to([*(place[:2] - way / far * 0.3 * self.distance), 0.0], speed=self.speed)
        if self.doing == 'help' and near:
            self.doing, self.finished = 'there', True
            self.events['there'] = sim.t
            pilot.hold()

    def metrics(self):
        names = {'told': 'told_s', 'there': 'there_s'}
        return {names[k]: float(v) for k, v in self.events.items() if k in names}
