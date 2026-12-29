"""A ROS 2 node that sails circles around a point.

    ros2 launch oceantwin_ros sim.launch.py scenario:=/path/to/circle.yaml
    python3 circle.py
"""
from math import atan2, hypot, pi

import rclpy
from oceantwin_msgs.msg import Course
from nav_msgs.msg import Odometry
from rclpy.node import Node


class Circle(Node):
    def __init__(self):
        super().__init__('circle')
        self.east = self.declare_parameter('east', 40.0).value
        self.north = self.declare_parameter('north', 0.0).value
        self.radius = self.declare_parameter('radius', 25.0).value
        self.out = self.create_publisher(Course, '/boat/cmd_course', 10)
        self.create_subscription(Odometry, '/boat/odom', self.on_odom, 10)

    def on_odom(self, message):
        place = message.pose.pose.position                    # x is east, y is north
        de, dn = place.x - self.east, place.y - self.north
        error = hypot(de, dn) - self.radius                   # m, positive outside
        inward = max(-1.2, min(1.2, error / 10.0))            # rad
        course = Course(header=message.header, speed=1.2, over_ground=True)
        course.direction = atan2(de, dn) + pi / 2 + inward    # from north, clockwise
        self.out.publish(course)


def main():
    rclpy.init()
    rclpy.spin(Circle())


if __name__ == '__main__':
    main()
