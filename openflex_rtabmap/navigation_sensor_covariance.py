"""Condition wheel/IMU inputs before navigation EKF fusion.

The swerve controller and Livox driver publish zero covariance entries. ROS
messages use zero as a real variance, so robot_localization treats those
measurements as nearly perfect and lets small wheel/IMU disagreement create
large map->odom corrections. The relay assigns conservative covariances and
subtracts gyro bias measured only during a verified standstill.
"""

from copy import deepcopy
import time

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Imu

from .policy import StationaryGyroBiasEstimator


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
