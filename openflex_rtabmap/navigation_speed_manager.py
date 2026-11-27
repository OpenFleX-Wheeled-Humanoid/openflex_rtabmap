"""Runtime speed-limit state publisher for OpenFlex navigation.

The request is sent through Nav2's SpeedLimit interface to the independent
linear/yaw MPPI adapter and the final command limiter. Both are live maximums, not cruise-speed requests; MPPI may choose a
lower speed for path tracking or obstacle avoidance. Updating a slider does
not rewrite controller parameters or reset the active optimizer.
"""

import time

import rclpy
from nav2_msgs.msg import SpeedLimit
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import Float64

from .policy import clamp_navigation_speed, clamp_navigation_yaw_speed


class NavigationSpeedManager(Node):
    def __init__(self):
        super().__init__('navigation_speed_manager')
        self.declare_parameter('input_topic', '/rtabmap/navigation_speed_limit')
        self.declare_parameter('output_topic', '/speed_limit')
        self.declare_parameter('yaw_input_topic', '/rtabmap/navigation_yaw_speed_limit')
        self.declare_parameter('yaw_output_topic', '/rtabmap/navigation_yaw_limit')
        self.declare_parameter('active_speed_topic', '/rtabmap/navigation_speed_limit_active')
        self.declare_parameter('active_yaw_speed_topic', '/rtabmap/navigation_yaw_speed_limit_active')
        self.declare_parameter('default_speed', 0.15)
        self.declare_parameter('minimum_speed', 0.10)
        self.declare_parameter('maximum_speed', 1.00)
        self.declare_parameter('default_yaw_speed', 0.50)
        self.declare_parameter('minimum_yaw_speed', 0.20)
        self.declare_parameter('maximum_yaw_speed', 1.00)
        self.declare_parameter('limit_update_frequency', 20.0)
        self.declare_parameter('linear_ramp_up', 0.20)
        self.declare_parameter('linear_ramp_down', 0.40)
        self.declare_parameter('yaw_ramp_up', 0.30)
        self.declare_parameter('yaw_ramp_down', 0.60)
        self.default_speed = float(self.get_parameter('default_speed').value)
        self.default_yaw_speed = float(self.get_parameter('default_yaw_speed').value)
        self.minimum_speed = float(self.get_parameter('minimum_speed').value)
        self.maximum_speed = float(self.get_parameter('maximum_speed').value)
        self.speed = clamp_navigation_speed(
            self.get_parameter('default_speed').value,
            self.minimum_speed, self.maximum_speed)
        self.target_speed = self.speed
        self.minimum_yaw_speed = float(self.get_parameter('minimum_yaw_speed').value)
        self.maximum_yaw_speed = float(self.get_parameter('maximum_yaw_speed').value)
        self.yaw_speed = clamp_navigation_yaw_speed(
            self.get_parameter('default_yaw_speed').value,
            self.minimum_yaw_speed, self.maximum_yaw_speed)
        self.target_yaw_speed = self.yaw_speed
        self.linear_ramp_up = max(0.01, float(self.get_parameter('linear_ramp_up').value))
        self.linear_ramp_down = max(0.01, float(self.get_parameter('linear_ramp_down').value))
        self.yaw_ramp_up = max(0.01, float(self.get_parameter('yaw_ramp_up').value))
        self.yaw_ramp_down = max(0.01, float(self.get_parameter('yaw_ramp_down').value))
        self.publisher = self.create_publisher(
            SpeedLimit, self.get_parameter('output_topic').value, 2)
        self.create_subscription(
            Float64, self.get_parameter('input_topic').value, self.on_speed, 2)
        self.yaw_publisher = self.create_publisher(
            Float64, self.get_parameter('yaw_output_topic').value, 2)
        self.active_speed_publisher = self.create_publisher(
            Float64, self.get_parameter('active_speed_topic').value, 2)
        self.active_yaw_speed_publisher = self.create_publisher(
            Float64, self.get_parameter('active_yaw_speed_topic').value, 2)
        self.create_subscription(
            Float64, self.get_parameter('yaw_input_topic').value, self.on_yaw_speed, 2)
        # The limiter is in the command path, so the active value is available
        # immediately after the manager accepts a bounded request.
        self.applied_speed = self.speed
        self.applied_yaw_speed = self.yaw_speed
        self.last_update = time.monotonic()
        update_frequency = max(
            5.0, float(self.get_parameter('limit_update_frequency').value))
        self.create_timer(1.0 / update_frequency, self.update_limits)
        self.publish()
        self.get_logger().info(
            'navigation limits linear=%.2f m/s yaw=%.2f rad/s' %
            (self.speed, self.yaw_speed))

    def on_speed(self, message):
        requested = float(message.data)
        limited = clamp_navigation_speed(requested, self.minimum_speed, self.maximum_speed)
        if limited != requested:
            self.get_logger().warn(
                'requested speed %.2f m/s clipped to %.2f m/s' % (requested, limited))
        if limited != self.target_speed:
            self.target_speed = limited
            self.get_logger().info(
                'navigation speed target set to %.2f m/s' % self.target_speed)

    def on_yaw_speed(self, message):
        requested = float(message.data)
        limited = clamp_navigation_yaw_speed(
            requested, self.minimum_yaw_speed, self.maximum_yaw_speed)
        if limited != requested:
            self.get_logger().warn(
                'requested yaw speed %.2f rad/s clipped to %.2f rad/s' %
                (requested, limited))
        if limited != self.target_yaw_speed:
            self.target_yaw_speed = limited
            self.get_logger().info(
                'navigation yaw speed target set to %.2f rad/s' % self.target_yaw_speed)

    @staticmethod
    def _approach(current, target, up_rate, down_rate, dt):
        if target == current:
            return target
        rate = up_rate if target > current else down_rate
        step = rate * max(0.0, min(dt, 0.2))
        if abs(target - current) <= step:
            return target
        return current + step if target > current else current - step

    def update_limits(self):
        now = time.monotonic()
        dt = now - self.last_update
        self.last_update = now
        self.speed = self._approach(
            self.speed, self.target_speed, self.linear_ramp_up,
            self.linear_ramp_down, dt)
        self.yaw_speed = self._approach(
            self.yaw_speed, self.target_yaw_speed, self.yaw_ramp_up,
            self.yaw_ramp_down, dt)
        self.applied_speed = self.speed
        self.applied_yaw_speed = self.yaw_speed
        self.publish()

    def publish(self):
        message = SpeedLimit()
        message.percentage = False
        message.speed_limit = self.speed
        message.header.stamp = self.get_clock().now().to_msg()
        self.publisher.publish(message)
        self.yaw_publisher.publish(Float64(data=self.yaw_speed))
        self.active_speed_publisher.publish(Float64(data=self.applied_speed))
        self.active_yaw_speed_publisher.publish(Float64(data=self.applied_yaw_speed))


def main():
    rclpy.init()
    node = NavigationSpeedManager()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
