"""Manual/Nav2 command arbitration with an explicit localization interlock."""

import time

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy._rclpy_pybind11 import RCLError
from geometry_msgs.msg import Twist
from rclpy.node import Node
from std_msgs.msg import Bool, String

from .policy import CommandArbiter, LocalizationGate, scale_command


def as_tuple(msg):
    return (msg.linear.x, msg.linear.y, msg.angular.z)


def as_twist(command):
    message = Twist()
    message.linear.x, message.linear.y, message.angular.z = command
    return message


class CommandArbiterNode(Node):
    def __init__(self):
        super().__init__('rtabmap_command_arbiter')
        self.declare_parameter('manual_timeout', 0.35)
        self.declare_parameter('navigation_timeout', 0.35)
        self.declare_parameter('localization_timeout', 0.75)
        self.declare_parameter('require_localization_for_navigation', True)
        self.declare_parameter('odom_tracking_speed_scale', 0.30)
        self.declare_parameter('manual_topic', '/cmd_vel')
        self.declare_parameter('navigation_topic', '/rtabmap/cmd_vel_nav')
        self.declare_parameter('output_topic', '/rtabmap/cmd_vel_raw')
        self.arbiter = CommandArbiter(
            self.get_parameter('manual_timeout').value,
            self.get_parameter('navigation_timeout').value,
        )
        self.gate = LocalizationGate(self.get_parameter('localization_timeout').value)
        self.require_localization = self.get_parameter('require_localization_for_navigation').value
        self.was_manual = False
        self.localization_state = 'uninitialized'
        manual_topic = self.get_parameter('manual_topic').value
        navigation_topic = self.get_parameter('navigation_topic').value
        output_topic = self.get_parameter('output_topic').value
        self.publisher = self.create_publisher(Twist, output_topic, 2)
        self.override_publisher = self.create_publisher(Bool, '/rtabmap/manual_override', 2)
        self.create_subscription(Twist, manual_topic, self.on_manual, 2)
        self.create_subscription(Twist, navigation_topic, self.on_navigation, 2)
        self.create_subscription(String, '/rtabmap/localization_state', self.on_state, 2)
        self.create_timer(0.05, self.publish_command)
        self.get_logger().info(
            'arbitrating manual=%s navigation=%s output=%s' %
            (manual_topic, navigation_topic, output_topic))

    def on_manual(self, message):
        self.arbiter.update_manual(as_tuple(message), time.monotonic())

    def on_navigation(self, message):
        self.arbiter.update_navigation(as_tuple(message), time.monotonic())

    def on_state(self, message):
        self.gate.update(message.data, time.monotonic())
        self.localization_state = message.data

    def publish_command(self):
        allow_navigation = not self.require_localization or self.gate.allow_navigation(time.monotonic())
        command, source = self.arbiter.select(time.monotonic(), allow_navigation)
        if source == 'navigation' and self.localization_state == 'odom_tracking':
            command = scale_command(
                command, self.get_parameter('odom_tracking_speed_scale').value)
        self.publisher.publish(as_twist(command))
        manual = Bool(data=source == 'manual')
        if manual.data != self.was_manual:
            self.get_logger().info('manual override %s' % ('enabled' if manual.data else 'released'))
        self.was_manual = manual.data
        self.override_publisher.publish(manual)


def main():
    rclpy.init()
    node = CommandArbiterNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException, RCLError):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
