"""Low-speed travel-direction filter between MPPI and the velocity smoother.

The velocity smoother limits acceleration per axis, which still passes the
2-3 Hz direction ripple that makes the four steering modules swing at
0.15 m/s. This node filters only the direction of travel and the yaw rate at
low speed (see ``LowSpeedHeadingFilter``); the speed magnitude is untouched.
"""

import time

import rclpy
from geometry_msgs.msg import Twist
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node

from .policy import LowSpeedHeadingFilter


class NavigationHeadingFilter(Node):
    def __init__(self):
        super().__init__('navigation_heading_filter')
        self.declare_parameter('input_topic', '/rtabmap/cmd_vel_nav_mppi')
        self.declare_parameter('output_topic', '/rtabmap/cmd_vel_nav_heading_filtered')
        self.declare_parameter('time_constant', 0.50)
        self.declare_parameter('yaw_time_constant', 0.50)
        self.declare_parameter('full_filter_speed', 0.25)
        self.declare_parameter('release_speed', 0.40)
        self.declare_parameter('stop_speed', 0.02)
        self.declare_parameter('maximum_filtered_turn', 1.20)
        self.declare_parameter('input_timeout', 0.25)
        self.filter = LowSpeedHeadingFilter(
            time_constant=self.get_parameter('time_constant').value,
            yaw_time_constant=self.get_parameter('yaw_time_constant').value,
            full_filter_speed=self.get_parameter('full_filter_speed').value,
            release_speed=self.get_parameter('release_speed').value,
            stop_speed=self.get_parameter('stop_speed').value,
            maximum_filtered_turn=self.get_parameter('maximum_filtered_turn').value,
            input_timeout=self.get_parameter('input_timeout').value)
        self.publisher = self.create_publisher(
            Twist, self.get_parameter('output_topic').value, 2)
        self.create_subscription(
            Twist, self.get_parameter('input_topic').value, self.on_command, 2)

    def on_command(self, message):
        # Republish on every input so the smoother's own timeout still applies.
        filtered = self.filter.update(
            time.monotonic(), (message.linear.x, message.linear.y, message.angular.z))
        output = Twist()
        output.linear.x, output.linear.y, output.angular.z = filtered
        self.publisher.publish(output)


def main():
    rclpy.init()
    node = NavigationHeadingFilter()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
