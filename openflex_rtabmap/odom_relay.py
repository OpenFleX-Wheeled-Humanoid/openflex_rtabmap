"""Bridge ICP's sensor-data QoS odometry to Nav2's reliable control input."""

import rclpy
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy


class OdomRelay(Node):
    def __init__(self):
        super().__init__('rtabmap_nav_odom_relay')
        self.declare_parameter('input_topic', '/rtabmap/odom')
        self.declare_parameter('output_topic', '/rtabmap/odom_nav')
        reliable_qos = QoSProfile(depth=2, reliability=ReliabilityPolicy.RELIABLE)
        sensor_qos = QoSProfile(
            depth=2, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.publisher = self.create_publisher(
            Odometry, self.get_parameter('output_topic').value, reliable_qos)
        self.create_subscription(
            Odometry, self.get_parameter('input_topic').value,
            self.publisher.publish, sensor_qos)


def main():
    rclpy.init()
    node = OdomRelay()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
