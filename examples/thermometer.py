"""A sensor of your own. The numbers are only an example."""


class Thermometer:
    def __init__(self, surface=18.0, gradient=0.05, noise=0.02):
        self.surface, self.gradient, self.noise = surface, gradient, noise

    def measure(self, sim, rng, others):
        """sim is the simulator of the vehicle: position in north, east, down, attitude R, velocity nu, time t, ocean."""
        depth = max(sim.position[2], 0.0)
        return {'temperature': self.surface - self.gradient * depth + self.noise * rng.standard_normal()}

    # Only for ROS 2. Without these two the measurement goes out as std_msgs/Float64MultiArray.
    # from sensor_msgs.msg import Temperature; ros_type = Temperature
    # def to_ros(self, value, header): return Temperature(header=header, temperature=value['temperature'])
