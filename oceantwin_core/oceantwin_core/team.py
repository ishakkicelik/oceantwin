"""Vehicles of different kinds that tell each other where they are and what they have found.

    teams:
      - members: [boat, drone]
        link: {type: radio}         # radio, acoustic or ideal, see link.py

Every member sends its report in turn: its own estimate of place, speed and attitude, what it does, and what it has found. The others know
only the reports that have arrived. A report needs its time in the air, it can get lost, and the loss grows with the distance. Radio
does not go through water, so an AUV hears and says nothing until it is at the surface.
"""
import numpy as np

from .entries import check
from .link import Link

ANTENNA = 0.3  # m, assumed: a vehicle whose middle is deeper than this under the surface has no radio


class Report(dict):
    """What one member told: time, position, velocity, euler, rates, doing, found and heard."""

    __getattr__ = dict.get


class Team:
    keys = ('name', 'members', 'link')

    def __init__(self, cfg, agents, seed):
        check(cfg, self.keys, 'a team', ('members',))
        names = cfg['members']
        if not isinstance(names, (list, tuple)) or len(names) < 2 or len(set(names)) != len(names):
            raise ValueError('a team needs two or more different members')
        missing = [n for n in names if n not in agents]
        if missing:
            raise ValueError(f"the team has the member '{missing[0]}', but there is no vehicle with this name")
        self.name, self.names, self.agents = cfg.get('name', 'team'), list(names), [agents[n] for n in names]
        self.link = Link({'type': 'radio', **(cfg.get('link') or {})}, len(names), seed, float(np.linalg.norm(self.agents[0].sim.ocean.wind.mean)))
        self.delays, self.last, self.silence = [], {}, 0.0
        for a in self.agents:
            if a.team is not None:
                raise ValueError(f'{a.name} is in two teams')
            a.team = self

    def _able(self, agent):
        sim = agent.sim
        if sim.capsized is not None:
            return False
        wet = not (sim.vehicle.on_surface or sim.vehicle.airborne)
        deep = wet and sim.position[2] + float(sim.ocean.elevation(sim.position[0], sim.position[1], sim.t)) > ANTENNA
        return self.link.kind == 'ideal' or (not deep if self.link.kind == 'radio' else not sim.vehicle.airborne)

    def step(self, t, step=None):
        """Before the time step of the vehicles: send and receive."""
        able = [self._able(a) for a in self.agents]
        reports = {}

        def report(i):
            if i not in reports:
                reports[i] = self.agents[i].report()
            return reports[i]
        for j, i, message in self.link.step(t, report, [a.sim.position for a in self.agents], able):
            old = self.agents[j].heard.get(self.names[i])
            if old is None or message.time >= old.time:
                self.agents[j].heard[self.names[i]] = message
            if old is not None:
                self.silence = max(self.silence, t - self.last[j, i])
            self.last[j, i] = t
            self.delays.append(t - message.time)

    def metrics(self, histories=None):
        link = self.link
        return {'members': self.names, 'messages_delivered': link.received / link.sent if link.sent else None,
                'delay_mean_s': float(np.mean(self.delays)) if self.delays else None, 'longest_silence_s': float(self.silence)}
