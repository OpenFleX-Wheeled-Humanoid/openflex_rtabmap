"""Align Livox IMU message headers to the ROS reception clock."""

from copy import copy

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Imu


class ImuTimeRelay(Node):
    """Republish IMU data with the same clock domain as the adapted LiDAR cloud."""

    def __init__(self):
        super().__init__('livox_imu_time_relay')
        self.declare_parameter('input_topic', '/livox/imu')
        self.declare_parameter('output_topic', '/rtabmap/imu_raw_aligned')
        self.declare_parameter('stamp_at_reception', True)
        self.stamp_at_reception = bool(self.get_parameter('stamp_at_reception').value)
        sensor_qos = QoSProfile(
            depth=2, reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE)
        self.publisher = self.create_publisher(
            Imu, self.get_parameter('output_topic').value, sensor_qos)
        self.create_subscription(
            Imu, self.get_parameter('input_topic').value, self.on_imu, sensor_qos)

    def on_imu(self, message):
        output = copy(message)
        output.header = copy(message.header)
        if self.stamp_at_reception:
            output.header.stamp = self.get_clock().now().to_msg()
        self.publisher.publish(output)


def main():
    rclpy.init()
    node = ImuTimeRelay()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException, RuntimeError):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
