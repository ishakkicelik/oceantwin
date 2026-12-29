"""Own code for the program: a sensor and a controller."""
from math import atan2, exp, pi, radians


class DyeSensor:
    """Concentration of a dye that leaves a pipe and drifts away with the current. The plume is invented."""

    def __init__(self, source=(60.0, -40.0), strength=100.0, noise=0.5):
        self.north, self.east = source
        self.strength, self.noise = strength, noise

    def measure(self, sim, rng, others):
        away = sim.position[1] - self.east                  # m, the current runs to the east
        value = 0.0
        if away > 0.0:
            width = 4.0 + 0.12 * away                       # m, the plume grows with the distance
            across = sim.position[0] - self.north
            value = self.strength * 4.0 / width * exp(-0.5 * (across / width) ** 2)
        return {'dye': value + self.noise * rng.standard_normal()}


class HeadingPI:
    """Keeps a heading with two propellers. The third part of the sum removes a constant error."""

    period = 0.05                                           # s between two calls

    def __init__(self, vehicle, heading=0.0, speed=60.0, kp=60.0, kd=80.0, ki=8.0):
        self.heading, self.speed = radians(heading), speed
        self.kp, self.kd, self.ki, self.total = kp, kd, ki, 0.0

    def update(self, state, dt, measurements):
        yaw = atan2(state.R[1, 0], state.R[0, 0])
        error = (self.heading - yaw + pi) % (2.0 * pi) - pi
        turn = self.kp * error - self.kd * state.nu[5] + self.ki * self.total
        if abs(turn) < 40.0:                                # do not collect the error when the motors are at their limit
            self.total += error * dt
        turn = min(max(turn, -40.0), 40.0)
        return [self.speed + turn, self.speed - turn]       # rad/s, port and starboard
