"""Apply the live operator speed ceilings to the final navigation command."""

import math

import rclpy
from geometry_msgs.msg import Twist
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import Float64

from .policy import (
    ModuleDeadbandGate, PerceptionSpeedGuard, clamp_navigation_speed, clamp_navigation_yaw_speed)


class NavigationSpeedLimiter(Node):
    def __init__(self):
        super().__init__('navigation_speed_limiter')
        self.declare_parameter('input_topic', '/rtabmap/cmd_vel_nav')
        self.declare_parameter('output_topic', '/rtabmap/cmd_vel_nav_speed_limited')
        self.declare_parameter('speed_topic', '/rtabmap/navigation_speed_limit')
        self.declare_parameter('yaw_speed_topic', '/rtabmap/navigation_yaw_speed_limit')
        self.declare_parameter('default_speed', 0.15)
        self.declare_parameter('minimum_speed', 0.10)
        self.declare_parameter('maximum_speed', 1.00)
        # Deprecated compatibility parameter; command floors are not applied.
        self.declare_parameter('command_deadband', 0.0)
        self.declare_parameter('default_yaw_speed', 0.50)
        self.declare_parameter('minimum_yaw_speed', 0.20)
        self.declare_parameter('maximum_yaw_speed', 1.00)
        # Swerve module deadband gate (see ModuleDeadbandGate); 0 disables it.
        self.declare_parameter('module_speed_deadband', 0.0)
        self.declare_parameter('half_wheelbase', 0.21)
        self.declare_parameter('half_track', 0.2735)
        self.declare_parameter('deadband_resume_cycles', 3)
        # Motion direction limits from the chassis front (see PerceptionSpeedGuard).
        self.declare_parameter('perception_clear_angle_deg', 90.0)
        self.declare_parameter('perception_visible_angle_deg', 135.0)
        self.declare_parameter('perception_edge_speed', 0.10)
        self.declare_parameter('perception_blind_speed', 0.10)

        self.perception_guard = PerceptionSpeedGuard(
            self.get_parameter('perception_clear_angle_deg').value,
            self.get_parameter('perception_visible_angle_deg').value,
            self.get_parameter('perception_edge_speed').value,
            self.get_parameter('perception_blind_speed').value)
        minimum_speed = float(self.get_parameter('minimum_speed').value)
        maximum_speed = float(self.get_parameter('maximum_speed').value)
        self.linear_limit = clamp_navigation_speed(
            self.get_parameter('default_speed').value,
            minimum_speed, maximum_speed)
        minimum_yaw = float(self.get_parameter('minimum_yaw_speed').value)
        maximum_yaw = float(self.get_parameter('maximum_yaw_speed').value)
        self.yaw_limit = clamp_navigation_yaw_speed(
            self.get_parameter('default_yaw_speed').value,
            minimum_yaw, maximum_yaw)
        self.minimum_speed = minimum_speed
        self.maximum_speed = maximum_speed
        # Keep the parameter for launch-file compatibility.  A navigation
        # limiter is an upper-bound stage: it must never turn a tiny MPPI
        # command into a larger command just to cross a chassis deadband.
        # The steering controller owns its physical deadband and can align
        # the modules while the commanded twist remains unchanged.
        self.minimum_yaw = minimum_yaw
        self.maximum_yaw = maximum_yaw
        self.deadband_gate = ModuleDeadbandGate(
            self.get_parameter('module_speed_deadband').value,
            self.get_parameter('half_wheelbase').value,
            self.get_parameter('half_track').value,
            self.get_parameter('deadband_resume_cycles').value)

        self.publisher = self.create_publisher(
            Twist, self.get_parameter('output_topic').value, 2)
        self.create_subscription(
            Twist, self.get_parameter('input_topic').value, self.on_command, 2)
        # This node is placed after velocity smoothing. A limit change is
        # therefore a hard bound on the exact command sent to the safety mux.
        self.create_subscription(
            Float64, self.get_parameter('speed_topic').value, self.on_speed, 2)
        self.create_subscription(
            Float64, self.get_parameter('yaw_speed_topic').value, self.on_yaw_speed, 2)

        self.get_logger().info(
            'navigation command limiter linear=%.2f m/s yaw=%.2f rad/s' %
            (self.linear_limit, self.yaw_limit))

    def on_speed(self, message):
        self.linear_limit = clamp_navigation_speed(
            message.data, self.minimum_speed, self.maximum_speed)

    def on_yaw_speed(self, message):
        self.yaw_limit = clamp_navigation_yaw_speed(
            message.data, self.minimum_yaw, self.maximum_yaw)

    def on_command(self, message):
        limited = Twist()
        limited.linear.z = message.linear.z
        limited.angular.x = message.angular.x
        limited.angular.y = message.angular.y

        vx = float(message.linear.x)
        vy = float(message.linear.y)
        wz = float(message.angular.z)
        planar_speed = math.hypot(vx, vy)

        if planar_speed > self.linear_limit > 0.0:
            scale = self.linear_limit / planar_speed
            vx *= scale
            vy *= scale
            # Preserve the curvature selected by MPPI when translation is
            # reduced, then apply the independent angular ceiling below.
            wz *= scale
        vx, vy, wz = self.perception_guard.limit(vx, vy, wz, self.linear_limit)
        # Do not lift small nonzero commands.  Scaling them here also scales
        # angular velocity, so a small terminal correction can become a full
        # rotation and keep the goal checker from ever settling.
        # Angular velocity has its own absolute operator ceiling in both
        # translation and in-place rotation.
        wz = max(-self.yaw_limit, min(self.yaw_limit, wz))
        # A command the wheel modules would not execute becomes a clean stop
        # instead of on/off module pulses (never lifted to cross the deadband).
        vx, vy, wz = self.deadband_gate.update(vx, vy, wz)

        limited.linear.x = vx
        limited.linear.y = vy
        limited.angular.z = wz
        self.publisher.publish(limited)


def main():
    rclpy.init()
    node = NavigationSpeedLimiter()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
