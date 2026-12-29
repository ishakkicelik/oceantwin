"""A method of your own to keep clear of other ships. Try it with

    oceantwin benchmark imazu --model survey_boat --avoid own_avoidance.py:TurnToStarboard

or in a scenario: avoid: {code: own_avoidance.py:TurnToStarboard, distance: 60}
"""
from math import atan2, hypot, radians


class TurnToStarboard:
    """The simplest rule: turn 40 degrees to starboard while somebody is close and comes closer."""

    def __init__(self, vehicle, distance=None):
        self.distance = distance or 40.0 * vehicle.size[0]

    def update(self, t, position, velocity, path, speed, others, world=None):
        """Called 20 times per second. Everything is in meters, north and east.

        path: the points of the route that are still ahead. others: {name: (position, velocity, length)}.
        Return None to stay on the route, or (course over ground in rad, speed in m/s).
        """
        for place, v, length in others.values():
            dn, de = place[0] - position[0], place[1] - position[1]
            closing = dn * (v[0] - velocity[0]) + de * (v[1] - velocity[1]) < 0.0
            if closing and hypot(dn, de) < self.distance:
                n, e = path[1] - path[0]
                return atan2(e, n) + radians(40), speed
        return None
