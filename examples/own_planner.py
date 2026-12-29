"""A planner of your own. It sees the chart and the other vehicles and says where to go. Try it with

    planner: {code: own_planner.py:Whiskers}

in a scenario, for example in find_a_way. The planner of OceanTwin itself is in oceantwin_core/mppi.py.
"""
from math import atan2

import numpy as np


class Whiskers:
    """Looks along 37 straight lines and takes the free one that is nearest to the route."""

    def __init__(self, vehicle, look=25.0, clearance=4.0):
        self.angles = np.radians(np.arange(-90, 91, 5))
        self.steps = np.linspace(1.0, look, 25)
        self.clearance = clearance + 0.5 * vehicle.size[1]
        self.way = self.ways = None  # optional: points (north, east) for the pictures, the chosen way and all ways

    def update(self, t, position, course, rate, moving, path, speed, others, world=None):
        """Called 20 times per second. Everything is in meters, seconds and radians, north and east.

        position: north, east, down. course, rate, moving: present course over ground, turn rate and speed. path: the points of
        the route that are still ahead. speed: the planned one. others: {name: (position, velocity, length)}.
        Return None to stay on the route, or (course over ground, speed).
        """
        aim = path[0] + (path[1] - path[0]) / np.linalg.norm(path[1] - path[0]) * 15.0 - position[:2]
        turns = atan2(aim[1], aim[0]) + self.angles
        lines = position[:2] + self.steps[:, None] * np.stack([np.cos(turns), np.sin(turns)], -1)[:, None]
        free = np.full(lines.shape[:2], np.inf)
        if world is not None and world.structures:
            points = lines.reshape(-1, 2)
            free = world.clearance(np.column_stack([points, np.full(len(points), position[2])])).reshape(free.shape)
        for place, velocity, length in others.values():
            there = place[:2] + self.steps[:, None] / speed * velocity[:2]
            free = np.minimum(free, np.linalg.norm(lines - there, axis=-1) - 0.5 * length)
        blocked = free < self.clearance
        length = np.where(blocked.any(1), self.steps[np.argmax(blocked, 1)], self.steps[-1])
        best = int(np.argmax(length - 4.0 * np.abs(self.angles)))
        self.way, self.ways = lines[best], lines
        return float(turns[best]), speed if length[best] > 6.0 else 0.3 * speed
