"""A controller of your own: the Otter keeps a heading with two propellers."""
from math import atan2, pi, radians


class HeadingControl:
    def __init__(self, vehicle, heading=0.0, speed=60.0, kp=60.0, kd=80.0):
        self.heading, self.speed, self.kp, self.kd = radians(heading), speed, kp, kd

    def update(self, state, dt, measurements):
        """Called 20 times per second. Returns the shaft speeds of the port and the starboard propeller in rad/s."""
        yaw = atan2(state.R[1, 0], state.R[0, 0])
        error = (self.heading - yaw + pi) % (2.0 * pi) - pi
        turn = self.kp * error - self.kd * state.nu[5]
        turn = min(max(turn, -40.0), 40.0)
        return [self.speed + turn, self.speed - turn]
