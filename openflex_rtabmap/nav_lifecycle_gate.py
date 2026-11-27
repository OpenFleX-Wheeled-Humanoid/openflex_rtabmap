"""Publish navigation availability without tearing down Nav2 servers.

Nav2 action servers must remain available while localization quality changes.
The command arbiter is responsible for stopping navigation commands when the
pose is not safe to use; repeatedly pausing and restarting Nav2 makes an
in-flight goal impossible to replace from RViz and creates lifecycle races.
"""

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy._rclpy_pybind11 import RCLError
from rclpy.node import Node
from std_msgs.msg import Bool, String


class NavLifecycleGate(Node):
    def __init__(self):
        super().__init__('rtabmap_nav_lifecycle_gate')
        self.map_pose_ready = False
        self.manual_override = False
        self.navigation_enabled_publisher = self.create_publisher(
            Bool, '/rtabmap/navigation_enabled', 2)
        self.create_subscription(String, '/rtabmap/localization_state', self.on_state, 2)
        self.create_subscription(Bool, '/rtabmap/manual_override', self.on_override, 2)
        # Keep a latched-like stream available to late subscribers without
        # using lifecycle service calls. Nav2 remains active for goal preemption.
        self.create_timer(0.5, self.publish_navigation_state)
        self.publish_navigation_state()

    def on_state(self, message):
        # ``odom_tracking`` is the bounded EKF continuation window after an
        # RTAB-Map registration gap. The command arbiter accepts it too.
        self.map_pose_ready = message.data in ('global', 'tracking', 'odom_tracking')
        self.publish_navigation_state()

    def on_override(self, message):
        self.manual_override = message.data
        self.publish_navigation_state()

    def publish_navigation_state(self):
        enabled = self.map_pose_ready and not self.manual_override
        self.navigation_enabled_publisher.publish(Bool(data=enabled))


def main():
    rclpy.init()
    node = NavLifecycleGate()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException, RCLError):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
