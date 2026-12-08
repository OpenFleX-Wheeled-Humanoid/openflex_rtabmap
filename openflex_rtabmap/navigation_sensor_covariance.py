"""Condition wheel/IMU inputs before navigation EKF fusion.

The swerve controller and Livox driver publish zero covariance entries. ROS
messages use zero as a real variance, so robot_localization treats those
measurements as nearly perfect and lets small wheel/IMU disagreement create
large map->odom corrections. The relay assigns conservative covariances and
subtracts gyro bias measured only during a verified standstill.

LiDAR ICP odometry is relayed as a pose in the EKF's own odom frame. ICP's
pose starts at zero and restarts after every reset, so it is anchored to the
filtered pose at its first sample and re-anchored after a gap, a reset or an
inconsistent jump. While ICP tracks, its pose corrects wheel slip and gyro
drift; a re-anchor never moves /odom_fused.
"""

from collections import deque
from copy import deepcopy
import math
import time

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Imu

from .policy import StationaryGyroBiasEstimator

# rtabmap marks a lost odometry with 9999 variances.
ICP_LOST_VARIANCE = 1000.0
# Planar covariance indices: x, y, yaw.
PLANAR_DIAGONAL = (0, 7, 35)


def _wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def _yaw(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def compose(a, b):
    """Planar pose a (+) b, poses as (x, y, yaw)."""
    c, s = math.cos(a[2]), math.sin(a[2])
    return (a[0] + c * b[0] - s * b[1], a[1] + s * b[0] + c * b[1], _wrap(a[2] + b[2]))


def inverse(a):
    c, s = math.cos(a[2]), math.sin(a[2])
    return (-c * a[0] - s * a[1], s * a[0] - c * a[1], _wrap(-a[2]))


def icp_sample_valid(message):
    """False for a lost or malformed ICP odometry sample."""
    pose = message.pose.pose
    values = (pose.position.x, pose.position.y, pose.orientation.z, pose.orientation.w)
    diagonal = [message.pose.covariance[i] for i in PLANAR_DIAGONAL] + [
        message.twist.covariance[i] for i in PLANAR_DIAGONAL]
    if not all(math.isfinite(v) for v in values + tuple(diagonal)):
        return False
    return max(diagonal) < ICP_LOST_VARIANCE


class PoseHistory:
    """Recent filtered poses, interpolated at an ICP scan stamp."""

    def __init__(self, length=2.0, max_extrapolation=0.05):
        self.samples = deque()
        self.length = length
        self.max_extrapolation = max_extrapolation

    def add(self, stamp, pose):
        if self.samples and stamp <= self.samples[-1][0]:
            if stamp < self.samples[-1][0] - self.length:
                self.samples.clear()  # time went backwards (sim restart)
            else:
                return
        self.samples.append((stamp, pose))
        while self.samples and self.samples[0][0] < stamp - self.length:
            self.samples.popleft()

    def at(self, stamp):
        if not self.samples or stamp < self.samples[0][0]:
            return None
        last_stamp, last_pose = self.samples[-1]
        if stamp >= last_stamp:
            return last_pose if stamp - last_stamp <= self.max_extrapolation else None
        previous = self.samples[0]
        for sample in self.samples:
            if sample[0] >= stamp:
                t0, p0 = previous
                t1, p1 = sample
                ratio = 0.0 if t1 <= t0 else (stamp - t0) / (t1 - t0)
                return (p0[0] + ratio * (p1[0] - p0[0]), p0[1] + ratio * (p1[1] - p0[1]),
                        _wrap(p0[2] + ratio * _wrap(p1[2] - p0[2])))
            previous = sample
        return last_pose


class IcpPoseAnchor:
    """Express ICP poses in the filter's odom frame without ever jumping it.

    The anchor maps the ICP odometry frame onto the filter's odom frame. It is
    (re)set from the filtered pose at the first sample, after a gap, and when
    the ICP increment disagrees grossly with the filtered increment over the
    same interval (an ICP reset back to zero, or a wild match). After each
    anchor, the next warmup_samples consistent samples re-anchor too: a fresh
    ICP local map shifts its first scans by several cm (7 cm in replay). No
    anchor or warm-up sample is published, so they never move the filter.
    """

    def __init__(self, max_gap=0.5, max_step_translation=0.05,
                 max_step_rotation=math.radians(5.0), warmup_samples=5):
        self.max_gap = max_gap
        self.max_step_translation = max_step_translation
        self.max_step_rotation = max_step_rotation
        self.warmup_samples = warmup_samples
        self.warmup_left = 0
        self.anchor = None
        self.previous = None  # (stamp, icp_pose, filtered_pose)
        self.reanchors = 0

    def update(self, stamp, icp_pose, filtered_pose):
        """Return the ICP pose in the odom frame, or None when not published."""
        if filtered_pose is None:
            self.anchor = None
            self.previous = None
            return None
        previous = self.previous
        self.previous = (stamp, icp_pose, filtered_pose)
        consistent = False
        if self.anchor is not None and previous is not None and \
                0.0 < stamp - previous[0] <= self.max_gap:
            icp_step = compose(inverse(previous[1]), icp_pose)
            filtered_step = compose(inverse(previous[2]), filtered_pose)
            difference = compose(inverse(filtered_step), icp_step)
            consistent = (math.hypot(difference[0], difference[1]) <= self.max_step_translation and
                          abs(difference[2]) <= self.max_step_rotation)
        if not consistent or self.warmup_left > 0:
            if not consistent:
                self.reanchors += 1
                self.warmup_left = self.warmup_samples
            else:
                self.warmup_left -= 1
            self.anchor = compose(filtered_pose, inverse(icp_pose))
            return None
        return compose(self.anchor, icp_pose)


class NavigationSensorCovariance(Node):
    def __init__(self):
        super().__init__('navigation_sensor_covariance')
        self.declare_parameter('wheel_input_topic', '/odom')
        self.declare_parameter('wheel_output_topic', '/rtabmap/wheel_odom_navigation')
        self.declare_parameter('imu_input_topic', '/rtabmap/imu_filtered')
        self.declare_parameter('imu_output_topic', '/rtabmap/imu_navigation')
        self.declare_parameter('final_command_topic', '/rtabmap/cmd_vel_final')
        self.declare_parameter('stationary_bias_duration', 1.5)
        self.declare_parameter('stationary_bias_min_samples', 30)
        self.declare_parameter('wheel_linear_velocity_variance', 0.0025)
        self.declare_parameter('imu_yaw_rate_variance', 0.0025)
        self.declare_parameter('icp_input_topic', '/rtabmap/odom_icp')
        self.declare_parameter('icp_output_topic', '/rtabmap/odom_icp_navigation')
        self.declare_parameter('filtered_odom_topic', '/odom_fused')
        # Variances of the anchored ICP pose given to the EKF. In replay every
        # value from 0.0016 to 0.025 gave the same accuracy (end error 4 cm vs
        # 10 cm for wheel + IMU, heading within 0.2 deg of ICP); larger values
        # spread each scan's correction over more filter steps, so 0.025 is
        # the smoothest (largest 20 ms step 1.5 cm vs 0.8 cm without ICP).
        self.declare_parameter('icp_position_variance', 0.025)
        self.declare_parameter('icp_yaw_variance', 0.025)
        # Re-anchor when consecutive samples are further apart than this, or
        # when one ICP step differs from the filtered step by more than this.
        # Wheels and ICP normally differ by < 2 cm per 0.1 s scan; a looser
        # limit (25 cm) let a 7.8 cm single-scan ICP spike at standstill move
        # /odom_fused by 7.9 cm in replay.
        self.declare_parameter('icp_max_sample_gap', 0.5)
        self.declare_parameter('icp_max_step_translation', 0.05)
        self.declare_parameter('icp_max_step_rotation_deg', 5.0)
        self.declare_parameter('icp_warmup_samples', 5)
        self.icp_position_variance = float(self.get_parameter('icp_position_variance').value)
        self.icp_yaw_variance = float(self.get_parameter('icp_yaw_variance').value)
        self.icp_anchor = IcpPoseAnchor(
            float(self.get_parameter('icp_max_sample_gap').value),
            float(self.get_parameter('icp_max_step_translation').value),
            math.radians(float(self.get_parameter('icp_max_step_rotation_deg').value)),
            int(self.get_parameter('icp_warmup_samples').value))
        self.filtered_history = PoseHistory()
        self.stationary_bias_duration = float(
            self.get_parameter('stationary_bias_duration').value)
        self.stationary_bias_min_samples = int(
            self.get_parameter('stationary_bias_min_samples').value)
        self.bias_estimator = StationaryGyroBiasEstimator(
            self.stationary_bias_duration, self.stationary_bias_min_samples)
        self.last_wheel_velocity = None
        self.last_wheel_time = None
        self.last_command_velocity = None
        self.last_command_time = None
        self.sensor_freshness = 0.35
        self.wheel_variance = float(
            self.get_parameter('wheel_linear_velocity_variance').value)
        self.imu_variance = float(
            self.get_parameter('imu_yaw_rate_variance').value)
        reliable = QoSProfile(depth=2, reliability=ReliabilityPolicy.RELIABLE)
        sensor_qos = QoSProfile(
            depth=2, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.wheel_publisher = self.create_publisher(
            Odometry, self.get_parameter('wheel_output_topic').value, reliable)
        self.imu_publisher = self.create_publisher(
            Imu, self.get_parameter('imu_output_topic').value, reliable)
        self.create_subscription(
            Odometry, self.get_parameter('wheel_input_topic').value,
            self.on_wheel, sensor_qos)
        self.create_subscription(
            Imu, self.get_parameter('imu_input_topic').value,
            self.on_imu, sensor_qos)
        self.create_subscription(
            Twist, self.get_parameter('final_command_topic').value,
            self.on_final_command, reliable)
        self.icp_publisher = self.create_publisher(
            Odometry, self.get_parameter('icp_output_topic').value, reliable)
        self.create_subscription(
            Odometry, self.get_parameter('icp_input_topic').value,
            self.on_icp, sensor_qos)
        self.create_subscription(
            Odometry, self.get_parameter('filtered_odom_topic').value,
            self.on_filtered, reliable)

    def on_filtered(self, message):
        pose = message.pose.pose
        self.filtered_history.add(
            message.header.stamp.sec + message.header.stamp.nanosec * 1e-9,
            (pose.position.x, pose.position.y, _yaw(pose.orientation)))

    def on_icp(self, message):
        if not icp_sample_valid(message):
            return
        stamp = message.header.stamp.sec + message.header.stamp.nanosec * 1e-9
        pose = message.pose.pose
        icp_pose = (pose.position.x, pose.position.y, _yaw(pose.orientation))
        reanchors = self.icp_anchor.reanchors
        odom_pose = self.icp_anchor.update(stamp, icp_pose, self.filtered_history.at(stamp))
        if self.icp_anchor.reanchors != reanchors:
            self.get_logger().info(
                'LiDAR odometry anchored to /odom_fused (%d so far)' % self.icp_anchor.reanchors,
                throttle_duration_sec=5.0)
        if odom_pose is None:
            return
        output = deepcopy(message)
        output.header.frame_id = 'odom'
        output.pose.pose.position.x = odom_pose[0]
        output.pose.pose.position.y = odom_pose[1]
        output.pose.pose.position.z = 0.0
        output.pose.pose.orientation.x = 0.0
        output.pose.pose.orientation.y = 0.0
        output.pose.pose.orientation.z = math.sin(odom_pose[2] / 2.0)
        output.pose.pose.orientation.w = math.cos(odom_pose[2] / 2.0)
        # rtabmap reports a per-scan registration covariance that barely
        # varies between matches (0.0009-0.0018 m^2 in replay); a fixed,
        # tunable variance is more predictable.
        covariance = [0.0] * 36
        covariance[0] = covariance[7] = self.icp_position_variance
        covariance[35] = self.icp_yaw_variance
        output.pose.covariance = covariance
        self.icp_publisher.publish(output)

    def on_wheel(self, message):
        self.last_wheel_velocity = (
            message.twist.twist.linear.x,
            message.twist.twist.linear.y,
            message.twist.twist.angular.z,
        )
        self.last_wheel_time = time.monotonic()
        output = deepcopy(message)
        output.twist.covariance = list(message.twist.covariance)
        output.twist.covariance[0] = self.wheel_variance
        output.twist.covariance[7] = self.wheel_variance
        self.wheel_publisher.publish(output)

    def on_final_command(self, message):
        self.last_command_velocity = (
            message.linear.x, message.linear.y, message.angular.z)
        self.last_command_time = time.monotonic()

    def on_imu(self, message):
        now = time.monotonic()
        wheel_fresh = (
            self.last_wheel_time is not None and
            now - self.last_wheel_time <= self.sensor_freshness)
        command_fresh = (
            self.last_command_time is not None and
            now - self.last_command_time <= self.sensor_freshness)
        updated = False
        if wheel_fresh and command_fresh:
            gyro = (
                message.angular_velocity.x,
                message.angular_velocity.y,
                message.angular_velocity.z,
            )
            updated = self.bias_estimator.update(
                now, self.last_wheel_velocity, self.last_command_velocity, gyro)
        else:
            self.bias_estimator.reset_window()

        output = deepcopy(message)
        output.angular_velocity.x -= self.bias_estimator.bias[0]
        output.angular_velocity.y -= self.bias_estimator.bias[1]
        output.angular_velocity.z -= self.bias_estimator.bias[2]
        output.angular_velocity_covariance = list(message.angular_velocity_covariance)
        output.angular_velocity_covariance[8] = self.imu_variance
        self.imu_publisher.publish(output)
        if updated:
            self.get_logger().info(
                'stationary gyro bias estimate x=%.5f y=%.5f z=%.5f rad/s' %
                self.bias_estimator.bias,
                throttle_duration_sec=10.0)


def main():
    rclpy.init()
    node = NavigationSensorCovariance()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
