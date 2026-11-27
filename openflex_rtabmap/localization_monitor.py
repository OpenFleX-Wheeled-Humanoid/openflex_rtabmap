"""Publish an explicit localization state from RTAB-Map TF and sensor freshness."""

import math
import time

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy._rclpy_pybind11 import RCLError
from nav_msgs.msg import Odometry
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.time import Time
from rtabmap_msgs.msg import Info
from sensor_msgs.msg import PointCloud2
from rclpy.qos import (DurabilityPolicy, QoSProfile, ReliabilityPolicy)
from geometry_msgs.msg import PoseWithCovarianceStamped
from geometry_msgs.msg import Twist
from std_msgs.msg import Bool, String
from tf2_ros import Buffer, TransformException, TransformListener

from .policy import localization_state


class LocalizationMonitor(Node):
    def __init__(self):
        super().__init__('rtabmap_localization_monitor')
        self.declare_parameter('map_frame', 'map')
        self.declare_parameter('odom_frame', 'odom')
        self.declare_parameter('odom_topic', '/rtabmap/odom')
        self.declare_parameter('odom_reliability', 'best_effort')
        self.declare_parameter('sensor_timeout', 0.75)
        self.declare_parameter('info_timeout', 1.0)
        self.declare_parameter('match_timeout', 3.0)
        self.declare_parameter('tracking_timeout', 15.0)
        self.declare_parameter('odom_fallback_timeout', 3.0)
        # Beyond this odometry travel (m) since the last trusted map match, tracking
        # becomes lost: the smoother holds map->odom while matches disagree with
        # odometry, and odometry drift grows with distance. 0 disables the limit.
        self.declare_parameter('odom_only_max_distance', 0.0)
        self.declare_parameter('navigation_command_timeout', 0.5)
        self.declare_parameter('tf_timeout', 0.5)
        self.declare_parameter('tf_max_age', 1.0)
        self.sensor_timeout = float(self.get_parameter('sensor_timeout').value)
        self.info_timeout = float(self.get_parameter('info_timeout').value)
        self.match_timeout = float(self.get_parameter('match_timeout').value)
        self.tracking_timeout = float(self.get_parameter('tracking_timeout').value)
        self.odom_fallback_timeout = float(
            self.get_parameter('odom_fallback_timeout').value)
        self.odom_only_max_distance = max(0.0, float(
            self.get_parameter('odom_only_max_distance').value))
        self.odom_position = None
        self.odom_path = 0.0
        self.match_odom_path = None
        self.tf_timeout = float(self.get_parameter('tf_timeout').value)
        self.tf_max_age = float(self.get_parameter('tf_max_age').value)
        self.navigation_command_timeout = float(
            self.get_parameter('navigation_command_timeout').value)
        self.last_odom = None
        self.last_cloud = None
        self.last_info = None
        self.last_match = None
        self.manual_pose_received = False
        self.last_navigation_command = None
        self.correction_safe = True
        self.correction_active = False
        self.state = None
        self.last_map_tracking = None
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.publisher = self.create_publisher(String, '/rtabmap/localization_state', 2)
        odom_qos = QoSProfile(depth=2)
        odom_qos.reliability = (
            ReliabilityPolicy.RELIABLE
            if self.get_parameter('odom_reliability').value == 'reliable'
            else ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(
            Odometry, self.get_parameter('odom_topic').value,
            self.on_odom, odom_qos)
        sensor_qos = QoSProfile(
            depth=2, reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE)
        self.create_subscription(PointCloud2, '/rtabmap/scan_cloud', self.on_cloud, sensor_qos)
        self.create_subscription(Info, '/rtabmap/info', self.on_info, 2)
        self.create_subscription(String, '/rtabmap/localization_accepted',
                                 self.on_localization_accepted, 2)
        self.create_subscription(Bool, '/rtabmap/localization_correction_safe',
                                 self.on_correction_safety, 2)
        self.create_subscription(String, '/rtabmap/localization_correction_state',
                                 self.on_correction_state, 2)
        # RTAB-Map natively consumes this RViz topic. It is also the right
        # operator-visible boundary between automatic and manual localization.
        self.create_subscription(PoseWithCovarianceStamped, '/initialpose', self.on_initial_pose, 2)
        # Optional Nav2 AMCL fallback. A low-covariance AMCL pose is fresh
        # localization evidence; high-covariance global particles are ignored.
        self.create_subscription(PoseWithCovarianceStamped, '/amcl_pose', self.on_amcl_pose, 2)
        self.create_subscription(String, '/rtabmap/global_scan_localization',
                                 self.on_global_scan_localization, 2)
        self.create_subscription(Twist, '/rtabmap/cmd_vel_nav',
                                 self.on_navigation_command, 2)
        self.create_timer(0.1, self.evaluate)

    def on_odom(self, message):
        self.last_odom = time.monotonic()
        position = (message.pose.pose.position.x, message.pose.pose.position.y)
        if self.odom_position is not None:
            self.odom_path += math.hypot(
                position[0] - self.odom_position[0], position[1] - self.odom_position[1])
        self.odom_position = position

    def _record_match(self):
        self.last_match = time.monotonic()
        self.match_odom_path = self.odom_path

    def odom_only_distance(self):
        return None if self.match_odom_path is None else self.odom_path - self.match_odom_path

    def on_cloud(self, _message):
        self.last_cloud = time.monotonic()

    def on_info(self, message):
        now = time.monotonic()
        self.last_info = now
        del message

    def on_localization_accepted(self, message):
        if message.data == 'accepted':
            self._record_match()
            self.manual_pose_received = False

    def on_correction_safety(self, message):
        self.correction_safe = message.data

    def on_correction_state(self, message):
        if message.data == 'active':
            self.correction_active = True
        elif message.data == 'settled':
            self.correction_active = False
            self.correction_safe = True
            self._record_match()
            self.manual_pose_received = False

    def on_initial_pose(self, _message):
        self.manual_pose_received = True
        self.last_match = None
        self.match_odom_path = None

    def on_amcl_pose(self, message):
        # AMCL covariance only describes its local particle filter.  It is not
        # evidence that the global hypothesis is correct, so it cannot refresh
        # the global-match watchdog by itself.
        del message

    def on_global_scan_localization(self, message):
        if message.data == 'accepted':
            self._record_match()
            self.manual_pose_received = False

    def on_navigation_command(self, message):
        if (abs(message.linear.x) + abs(message.linear.y) +
                abs(message.angular.z) > 0.01):
            self.last_navigation_command = time.monotonic()

    def evaluate(self):
        now = time.monotonic()
        transform_available = False
        transform_age = None
        try:
            transform = self.tf_buffer.lookup_transform(
                self.get_parameter('map_frame').value,
                self.get_parameter('odom_frame').value,
                Time(), timeout=Duration(seconds=self.tf_timeout))
            transform_available = True
            transform_stamp = Time.from_msg(
                transform.header.stamp, clock_type=self.get_clock().clock_type)
            transform_age = max(
                0.0, (self.get_clock().now() - transform_stamp).nanoseconds / 1e9)
        except TransformException:
            pass
        if not self.correction_safe or self.correction_active:
            state = 'lost'
        else:
            state = localization_state(
                now, self.last_odom, self.last_cloud, self.last_info, self.last_match,
                self.manual_pose_received,
                transform_available, transform_age, self.sensor_timeout,
                self.info_timeout, self.match_timeout, self.tf_max_age,
                self.tracking_timeout,
                require_fresh_info=(
                    self.last_navigation_command is not None and
                    now - self.last_navigation_command <= self.navigation_command_timeout))
        travelled = self.odom_only_distance()
        if (state == 'tracking' and self.odom_only_max_distance > 0.0 and
                travelled is not None and travelled > self.odom_only_max_distance):
            state = 'lost'
            self.get_logger().warning(
                'No trusted map match for %.1f m of odometry travel; stopping until one '
                'arrives' % travelled, throttle_duration_sec=5.0)
        if state in ('global', 'tracking', 'initializing'):
            self.last_map_tracking = now
        # The EKF owns the continuous odom->base_link estimate.  A temporary
        # RTAB-Map observation or registration gap must therefore not clear a
        # valid Nav2 command in the same control cycle.  Keep following the
        # current map route for a bounded interval while fresh fused odometry
        # and the smoothed map->odom transform remain available.
        elif (state == 'lost' and self.correction_safe and self.last_map_tracking is not None and
              now - self.last_map_tracking <= self.odom_fallback_timeout and
              self.last_odom is not None and
              now - self.last_odom <= self.sensor_timeout and
              transform_available):
            state = 'odom_tracking'
        if state != self.state:
            self.state = state
            self.get_logger().info('localization state: %s' % state)
        self.publisher.publish(String(data=state))


def main():
    rclpy.init()
    node = LocalizationMonitor()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException, RCLError):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
