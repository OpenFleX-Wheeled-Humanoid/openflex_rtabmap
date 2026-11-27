"""Check the executed holonomic command against the local-costmap footprint.

Nav2's Humble Collision Monitor uses the live point cloud. This final-stage
guard additionally checks the local costmap, which includes the saved map,
before either simulation or hardware receives a command.
"""

import json
import math
import time

import numpy as np
import rclpy
from action_msgs.msg import GoalStatus, GoalStatusArray
from geometry_msgs.msg import Twist
from nav2_msgs.msg import Costmap
from nav_msgs.msg import Odometry, Path
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Bool, Header, String
from tf2_ros import Buffer, TransformListener

from openflex_rtabmap.policy import (
    CollisionApproachPolicy, CollisionSafeScaleSearch, CostmapGridView,
    GuardBrakingRamp, OverlapEscape, choose_overlap_escape,
    collision_monitor_suppressed,
    command_direction_compatible, command_is_safe,
    footprint_cost, footprint_lethal_penetrations, footprint_point_penetrations,
    lethal_overlap_is_non_deepening, minimum_executable_swerve_command,
    parse_footprint, swerve_peak_module_speed)


# Localization states whose map pose is trusted (RTAB-Map accepted a match, is
# propagating it, or is in the short odometry fallback after one).
MAP_TRUSTED_LOCALIZATION_STATES = ('global', 'tracking', 'odom_tracking')


class FreeCostmapView:
    """Same grid geometry as a costmap, every cell free."""

    def __init__(self, view):
        self.header = view.header
        self.metadata = view.metadata
        self.data = np.zeros_like(view.data)


def yaw_from_quaternion(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                      1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def twist_from(command):
    message = Twist()
    message.linear.x, message.linear.y, message.angular.z = (float(v) for v in command)
    return message


def footprint_blocked(costmap, pose, length=0.74, width=0.66, padding=0.03, footprint=None):
    return footprint_cost(costmap, pose, length, width, padding, footprint) >= 254


class SlowCommandWatchdog:
    """Request one replan when a distant goal gets commands but makes no progress."""

    def __init__(self, duration=3.0, maximum_speed=0.03, minimum_motion=0.04):
        self.duration = duration
        self.maximum_speed = maximum_speed
        self.minimum_motion = minimum_motion
        self.start = None
        self.start_pose = None
        self.requested = False

    def suspend(self):
        self.start = None
        self.start_pose = None

    def reset(self):
        self.suspend()
        self.requested = False

    def update(self, now, pose, command, active, goal_distance):
        if not active or pose is None or goal_distance is None:
            self.suspend()
            return False
        if goal_distance <= 0.35:
            self.reset()
            return False
        if self.requested:
            return False
        linear_speed = math.hypot(command[0], command[1])
        if linear_speed >= self.maximum_speed:
            # A brief stronger command after replanning is not proof that the
            # route is clear. A new RViz goal explicitly rearms the watchdog.
            self.suspend()
            return False
        if self.start is None:
            self.start = now
            self.start_pose = pose
            return False
        displacement = math.hypot(pose[0] - self.start_pose[0],
                                  pose[1] - self.start_pose[1])
        heading_change = abs(math.atan2(
            math.sin(pose[2] - self.start_pose[2]),
            math.cos(pose[2] - self.start_pose[2])))
        if displacement >= self.minimum_motion or heading_change >= 0.06:
            self.start = now
            self.start_pose = pose
            return False
        if now - self.start >= self.duration:
            self.requested = True
            return True
        return False


def slow_watchdog_eligible(safe, navigation_active, route_available,
                           replan_issued, manual, entry_phase,
                           localization_state):
    return (safe and navigation_active and route_available and
            not replan_issued and not manual and
            entry_phase in ('PENDING', 'FOLLOW') and
            localization_state in ('global', 'tracking'))


class BlockedCorridorPolicy:
    """Keep retrying a blocked global route while the navigation goal is active."""

    def __init__(self, confirmation_seconds=0.75, retry_seconds=3.0):
        self.confirmation_seconds = max(0.0, float(confirmation_seconds))
        self.retry_seconds = max(0.0, float(retry_seconds))
        self.blocked_since = None
        self.last_attempt = None
        self.attempts = 0

    def reset(self):
        self.blocked_since = None
        self.last_attempt = None
        self.attempts = 0

    def update(self, now, blocked):
        if not blocked:
            self.reset()
            return None
        if self.blocked_since is None:
            self.blocked_since = now
            return None
        if now - self.blocked_since < self.confirmation_seconds:
            return None
        if self.last_attempt is not None and now - self.last_attempt < self.retry_seconds:
            return None
        self.attempts += 1
        self.last_attempt = now
        return self.attempts


class RecoveryEpisodeProgress:
    """Rearm recovery only after safe normal tracking makes goal progress."""

    def __init__(self, minimum_progress, clear_after):
        self.minimum_progress = max(0.0, float(minimum_progress))
        self.clear_after = max(0.0, float(clear_after))
        self.start_goal_distance = None
        self.progress_observed = False
        self.safe_progress_since = None
        self.safe_progress_start_distance = None

    @property
    def active(self):
        return self.start_goal_distance is not None

    def reset(self):
        self.start_goal_distance = None
        self.progress_observed = False
        self.safe_progress_since = None
        self.safe_progress_start_distance = None

    def pause(self):
        self.safe_progress_since = None
        self.safe_progress_start_distance = None

    def begin(self, goal_distance):
        if self.active or goal_distance is None:
            return False
        self.start_goal_distance = float(goal_distance)
        return True

    def update(self, now, goal_distance, safe, following, moving):
        if not safe or not following or not moving or goal_distance is None:
            self.pause()
            return False
        goal_distance = float(goal_distance)
        if not self.active:
            self.begin(goal_distance)
            return False
        if self.start_goal_distance - goal_distance >= self.minimum_progress:
            self.progress_observed = True
        if not self.progress_observed:
            return False
        if self.safe_progress_since is None:
            self.safe_progress_since = float(now)
            self.safe_progress_start_distance = goal_distance
            return self.clear_after == 0.0
        if float(now) - self.safe_progress_since < self.clear_after:
            return False
        interval_progress = self.safe_progress_start_distance - goal_distance
        if interval_progress < self.minimum_progress:
            self.safe_progress_since = float(now)
            self.safe_progress_start_distance = goal_distance
            return False
        self.reset()
        return True


class NavigationCostmapGuard(Node):
    def __init__(self):
        super().__init__('navigation_costmap_guard')
        self.declare_parameter('input_topic', '/rtabmap/cmd_vel_collision_checked')
        self.declare_parameter('output_topic', '/rtabmap/cmd_vel_final')
        self.declare_parameter('costmap_topic', '/local_costmap/costmap_raw')
        self.declare_parameter('odom_topic', '/odom_fused')
        self.declare_parameter('safety_cloud_topic', '')
        self.declare_parameter(
            'navigation_safety_cloud_topic',
            '/rtabmap/navigation_safety_cloud_odom')
        self.declare_parameter('safety_cloud_max_age', 0.50)
        self.declare_parameter('safety_cloud_transform_timeout', 0.05)
        self.declare_parameter('safety_cloud_min_height', -0.10)
        self.declare_parameter('safety_cloud_height_filtered', False)
        self.declare_parameter('safety_cloud_max_height', 2.50)
        self.declare_parameter('safety_cloud_max_range', 3.0)
        # The body already includes its safety padding; do not add it twice.
        self.declare_parameter('safety_cloud_point_padding', 0.0)
        # Collision Monitor handles the live cloud. This gate checks a short
        # held-command interval plus the acceleration-limited stopping path.
        self.declare_parameter('horizon', 0.50)
        self.declare_parameter('step', 0.05)
        self.declare_parameter('footprint_length', 0.74)
        self.declare_parameter('footprint_width', 0.66)
        self.declare_parameter('footprint_padding', 0.03)
        # The chassis collision outline (Nav2 '[[x, y], ...]', margin included). When
        # set it replaces the padded footprint_length x footprint_width rectangle.
        self.declare_parameter('footprint', '')
        self.footprint_text = None
        self.footprint_outline = None
        self.declare_parameter('escape_max_speed', 0.06)
        self.declare_parameter('escape_stop_velocity', 0.02)
        self.declare_parameter('escape_initial_clearance_distance', 0.70)
        self.declare_parameter('response_latency', 0.10)
        self.declare_parameter('max_linear_acceleration', 0.30)
        self.declare_parameter('max_angular_acceleration', 0.50)
        self.declare_parameter('max_linear_deceleration', 0.30)
        self.declare_parameter('max_angular_deceleration', 0.50)
        self.declare_parameter('module_speed_deadband', 0.02)
        self.declare_parameter('half_wheelbase', 0.21)
        self.declare_parameter('half_track', 0.2735)
        self.declare_parameter('enable_minimum_speed_boost', False)
        self.declare_parameter('minimum_executable_speed_margin', 1.25)
        self.declare_parameter('maximum_deadband_boost', 3.0)
        self.declare_parameter('minimum_deadband_goal_distance', 0.15)
        # Check the postprocessed twist through acceleration and braking; MPPI
        # scored its upstream trajectory before smoothing and arbitration.
        self.declare_parameter('predictive_costmap_guard', True)
        self.declare_parameter('slow_command_replan_seconds', 3.0)
        self.declare_parameter('slow_command_maximum_speed', 0.012)
        self.declare_parameter('collision_compression_ratio', 0.65)
        self.declare_parameter('collision_minimum_requested_speed', 0.06)
        self.declare_parameter('collision_minimum_requested_yaw_speed', 0.10)
        self.declare_parameter('collision_monitor_time_before_collision', 1.5)
        self.declare_parameter('collision_local_avoidance_seconds', 1.00)
        self.declare_parameter('collision_replan_retry_seconds', 3.0)
        # A blocked costmap sweep brakes along the configured deceleration when
        # that stop is itself collision-free, instead of stepping to zero.
        # MPPI, the planner and this guard all refuse to start from a footprint that
        # already overlaps a lethal cell. Standing still on one, back straight out
        # (or diagonally, or sideways) along a checked line, then ask for a replan.
        self.declare_parameter('overlap_escape_enabled', True)
        self.declare_parameter('overlap_escape_delay', 0.60)
        self.declare_parameter('overlap_escape_speed', 0.05)
        self.declare_parameter('overlap_escape_max_distance', 0.30)
        self.declare_parameter('overlap_escape_margin', 0.05)
        self.declare_parameter('overlap_escape_max_attempts', 3)
        self.declare_parameter('overlap_escape_retry_seconds', 2.0)
        # Manual driving is checked before it reaches the motors, like navigation:
        # the Collision Monitor output must pass the swept check (measured velocity,
        # latency, horizon, full stop) against the local costmap and the live cloud,
        # or it is braked/stopped. The monitor alone let a 0.03-0.05 m/s creep push
        # the chassis onto a box (navigation_session_20261111_145145, 148-155 s).
        # Only while the outline already touches something, the joystick command is
        # let through if its direction is clear: the sweep (commanded motion for
        # manual_clear_horizon, then a full stop) never deepens the overlap, lets
        # no new cell or live point into the outline, and leaves the overlap within
        # manual_clear_overlap_distance. Driving into the obstacle stays stopped.
        self.declare_parameter('manual_clear_override_enabled', True)
        self.declare_parameter('manual_clear_horizon', 1.0)
        self.declare_parameter('manual_clear_overlap_distance', 0.30)
        self.declare_parameter('manual_clear_max_speed', 0.15)
        self.declare_parameter('manual_clear_max_yaw_speed', 0.50)
        self.declare_parameter('blocked_braking_enabled', True)
        self.declare_parameter('blocked_reacceleration_hold', 0.40)
        # Until RTAB-Map has a trusted map pose (localization_state not in
        # MAP_TRUSTED_LOCALIZATION_STATES), the local costmap's static map is drawn
        # at a guessed pose, so manual driving ignores costmap cells and is checked
        # against the live safety cloud only. Real nearby returns still stop it, as
        # does the Collision Monitor upstream. Without a configured safety cloud the
        # costmap is kept, because nothing else would stop the chassis.
        self.declare_parameter('manual_ignore_map_until_localized', True)
        self.braking_ramp = GuardBrakingRamp(
            linear_deceleration=self.get_parameter('max_linear_deceleration').value,
            angular_deceleration=self.get_parameter('max_angular_deceleration').value,
            linear_acceleration=self.get_parameter('max_linear_acceleration').value,
            angular_acceleration=self.get_parameter('max_angular_acceleration').value,
            hold_seconds=self.get_parameter('blocked_reacceleration_hold').value)
        self.costmap = None
        self.pose = None
        self.velocity = (0.0, 0.0, 0.0)
        self.plan_goal = None
        self.plan_frame = None
        self.active_goal_id = None
        self.last_seen_goal_id = None
        self.slow_replan_issued_for_goal = False
        self.navigation_active = False
        self.route_available = False
        self.goal_start_pose = None
        self.goal_has_moved = False
        self.localization_state = None
        self.entry_phase = None
        self.escape_origin = None
        self.escape_initial_lethal_count = None
        self.escape_initial_lethal_cells = None
        self.escape_initial_lethal_penetrations = None
        self.escape_last_pose = None
        self.escape_travelled = 0.0
        self.escape_clearance_seen = False
        self.last_escape_rejection_event = 0.0
        self.overlap_escape = OverlapEscape(
            delay=self.get_parameter('overlap_escape_delay').value,
            max_attempts=self.get_parameter('overlap_escape_max_attempts').value,
            retry_seconds=self.get_parameter('overlap_escape_retry_seconds').value)
        self.last_progress_check = 0.0
        self.slow_command_watchdog = SlowCommandWatchdog(
            duration=float(self.get_parameter('slow_command_replan_seconds').value),
            maximum_speed=float(self.get_parameter('slow_command_maximum_speed').value))
        self.collision_approach_policy = CollisionApproachPolicy(
            compression_ratio=self.get_parameter('collision_compression_ratio').value,
            minimum_requested_speed=self.get_parameter(
                'collision_minimum_requested_speed').value,
            local_avoidance_seconds=self.get_parameter(
                'collision_local_avoidance_seconds').value,
            retry_seconds=self.get_parameter(
                'collision_replan_retry_seconds').value)
        self.collision_scale_search = CollisionSafeScaleSearch()
        self.declare_parameter('blocked_replan_confirmation_seconds', 0.75)
        self.declare_parameter('blocked_replan_retry_seconds', 3.0)
        self.blocked_corridor_policy = BlockedCorridorPolicy(
            self.get_parameter('blocked_replan_confirmation_seconds').value,
            self.get_parameter('blocked_replan_retry_seconds').value)
        self.recovery_episode_progress = RecoveryEpisodeProgress(
            self.slow_command_watchdog.minimum_motion,
            self.blocked_corridor_policy.retry_seconds)
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        sensor_qos = QoSProfile(
            depth=2, reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE)
        navigation_cloud_topic = str(self.get_parameter(
            'navigation_safety_cloud_topic').value)
        self.safety_cloud_odom_publisher = (
            self.create_publisher(
                PointCloud2, navigation_cloud_topic, sensor_qos)
            if navigation_cloud_topic else None)
        self.collision_detail_at = 0.0
        self.collision_detail_publisher = self.create_publisher(
            String, '/rtabmap/navigation_collision_detail', 2)
        self.costmap_at = 0.0
        self.pose_at = 0.0
        self.command_at = 0.0
        self.selected_command_at = 0.0
        self.selected_command = None
        self.intended_nav_command_at = 0.0
        self.intended_nav_command = None
        self.safety_cloud_points = None
        self.safety_cloud_at = 0.0
        self.safety_cloud_error_at = 0.0
        self.last_replan_at = 0.0
        self.manual = False
        self.status = None
        self.publisher = self.create_publisher(
            Twist, self.get_parameter('output_topic').value, 2)
        self.status_publisher = self.create_publisher(
            String, '/rtabmap/navigation_safety_guard_state', 2)
        self.local_avoidance_publisher = self.create_publisher(
            String, '/rtabmap/navigation_local_avoidance_state', 2)
        self.replan_event_publisher = self.create_publisher(
            String, '/rtabmap/navigation_replan_event', 2)
        self.recovery_episode_clear_publisher = self.create_publisher(
            Bool, '/rtabmap/navigation_recovery_episode_clear',
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.escape_rejection_publisher = self.create_publisher(
            String, '/rtabmap/navigation_escape_candidate_rejected', 2)
        self.create_subscription(Costmap, self.get_parameter('costmap_topic').value,
                                 self.on_costmap, 2)
        self.create_subscription(Odometry, self.get_parameter('odom_topic').value,
                                 self.on_odom, 2)
        self.create_subscription(Bool, '/rtabmap/manual_override',
                                 self.on_manual, 2)
        self.create_subscription(Path, '/plan', self.on_plan, 2)
        action_qos = QoSProfile(
            depth=2, reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(GoalStatusArray, '/navigate_to_pose/_action/status',
                                 self.on_navigation_status, action_qos)
        self.create_subscription(String, '/rtabmap/localization_state',
                                 self.on_localization_state, 2)
        self.create_subscription(String, '/rtabmap/navigation_entry_state',
                                 self.on_navigation_entry, 2)
        self.create_subscription(Bool, '/rtabmap/navigation_route_available',
                                 self.on_route_available, 2)
        self.create_subscription(String, '/rtabmap/navigation_replan_event',
                                 self.on_replan_event, 10)
        self.create_subscription(Twist, '/rtabmap/cmd_vel_selected',
                                 self.on_selected_command, 2)
        self.create_subscription(Twist, '/rtabmap/cmd_vel_nav_yaw_limited',
                                 self.on_intended_nav_command, 2)
        safety_cloud_topic = str(self.get_parameter('safety_cloud_topic').value)
        if safety_cloud_topic:
            self.create_subscription(
                PointCloud2, safety_cloud_topic, self.on_safety_cloud,
                sensor_qos)
        self.create_subscription(Twist, self.get_parameter('input_topic').value,
                                 self.on_command, 2)
        self.create_timer(0.05, self.on_watchdog)

    def on_costmap(self, message):
        self.costmap = CostmapGridView(message)
        self.costmap_at = time.monotonic()
        self._free_costmap = None

    def manual_costmap(self):
        """Costmap for manual checks: an all-free copy while the map pose is untrusted."""
        if (not bool(self.get_parameter('manual_ignore_map_until_localized').value) or
                not str(self.get_parameter('safety_cloud_topic').value) or
                self.localization_state in MAP_TRUSTED_LOCALIZATION_STATES):
            return self.costmap, False
        if getattr(self, '_free_costmap', None) is None:
            self._free_costmap = FreeCostmapView(self.costmap)
        return self._free_costmap, True

    def on_odom(self, message):
        if message.header.frame_id != 'odom':
            return
        p = message.pose.pose
        self.pose = (p.position.x, p.position.y, yaw_from_quaternion(p.orientation))
        twist = message.twist.twist
        self.velocity = (twist.linear.x, twist.linear.y, twist.angular.z)
        self.pose_at = time.monotonic()
        if self.navigation_active:
            if self.goal_start_pose is None:
                self.goal_start_pose = self.pose
            self.goal_has_moved |= math.hypot(
                self.pose[0] - self.goal_start_pose[0],
                self.pose[1] - self.goal_start_pose[1]) >= 0.08

    def on_manual(self, message):
        was_manual = self.manual
        self.manual = message.data
        if self.manual:
            self.slow_command_watchdog.reset()
            self.blocked_corridor_policy.reset()
            self.collision_approach_policy.reset()
        elif was_manual:
            self.slow_command_watchdog.reset()
            self.slow_replan_issued_for_goal = False

    def on_selected_command(self, message):
        self.selected_command_at = time.monotonic()
        self.selected_command = (
            message.linear.x, message.linear.y, message.angular.z)

    def on_intended_nav_command(self, message):
        self.intended_nav_command_at = time.monotonic()
        self.intended_nav_command = (
            message.linear.x, message.linear.y, message.angular.z)

    def on_safety_cloud(self, message):
        """Transform fresh safety returns once into the costmap frame."""
        try:
            transform = self.tf_buffer.lookup_transform(
                'odom', message.header.frame_id, Time(),
                timeout=Duration(seconds=float(self.get_parameter(
                    'safety_cloud_transform_timeout').value)))
            points = point_cloud2.read_points(message, skip_nans=False)
            if not {'x', 'y', 'z'}.issubset(points.dtype.names or ()):
                raise ValueError('safety cloud must contain x, y and z fields')
            source_xyz = np.column_stack((points['x'], points['y'], points['z'])).astype(
                np.float64, copy=False)
            valid = np.isfinite(source_xyz).all(axis=1)
            if not self.get_parameter('safety_cloud_height_filtered').value:
                robot_transform = self.tf_buffer.lookup_transform(
                    'base_link', message.header.frame_id, Time.from_msg(message.header.stamp),
                    timeout=Duration(seconds=float(self.get_parameter(
                        'safety_cloud_transform_timeout').value)))
                from openflex_rtabmap.global_obstacle_confirmation import GlobalObstacleConfirmation
                robot_xyz = GlobalObstacleConfirmation._transform_points(source_xyz, robot_transform)
                valid &= robot_xyz[:, 2] >= float(self.get_parameter('safety_cloud_min_height').value)
                valid &= robot_xyz[:, 2] <= float(self.get_parameter('safety_cloud_max_height').value)
            source_xyz = source_xyz[valid]

            rotation = transform.transform.rotation
            qx, qy, qz, qw = rotation.x, rotation.y, rotation.z, rotation.w
            matrix = np.array([
                [1.0 - 2.0 * (qy * qy + qz * qz), 2.0 * (qx * qy - qz * qw),
                 2.0 * (qx * qz + qy * qw)],
                [2.0 * (qx * qy + qz * qw), 1.0 - 2.0 * (qx * qx + qz * qz),
                 2.0 * (qy * qz - qx * qw)],
                [2.0 * (qx * qz - qy * qw), 2.0 * (qy * qz + qx * qw),
                 1.0 - 2.0 * (qx * qx + qy * qy)],
            ], dtype=np.float64)
            translation = transform.transform.translation
            target_xyz = source_xyz @ matrix.T + np.array(
                [translation.x, translation.y, translation.z], dtype=np.float64)
            if self.pose is not None:
                radius = max(0.5, float(self.get_parameter(
                    'safety_cloud_max_range').value))
                nearby = ((target_xyz[:, 0] - self.pose[0]) ** 2 +
                          (target_xyz[:, 1] - self.pose[1]) ** 2 <= radius * radius)
                target_xyz = target_xyz[nearby]
            self.safety_cloud_points = target_xyz[:, :2].copy()
            self.safety_cloud_at = time.monotonic()
            if self.safety_cloud_odom_publisher is not None:
                header = Header()
                header.stamp = message.header.stamp
                header.frame_id = 'odom'
                self.safety_cloud_odom_publisher.publish(
                    point_cloud2.create_cloud_xyz32(
                        header, target_xyz.astype(np.float32)))
        except Exception as error:
            self.safety_cloud_points = None
            self.safety_cloud_at = 0.0
            now = time.monotonic()
            if now - self.safety_cloud_error_at >= 2.0:
                self.safety_cloud_error_at = now
                self.get_logger().warning(
                    'cannot transform safety cloud into odom: %s' % error)

    def on_plan(self, message):
        if message.poses:
            self.plan_goal = (message.poses[-1].pose.position.x,
                              message.poses[-1].pose.position.y)
            self.plan_frame = message.header.frame_id

    def on_navigation_status(self, message):
        executing = [item for item in message.status_list
                     if item.status == GoalStatus.STATUS_EXECUTING]
        executing = max(executing, key=lambda item: (
            item.goal_info.stamp.sec, item.goal_info.stamp.nanosec),
            default=None)
        goal_id = bytes(executing.goal_info.goal_id.uuid) if executing else None
        if goal_id is not None and goal_id != self.last_seen_goal_id:
            self.slow_command_watchdog.reset()
            self.blocked_corridor_policy.reset()
            self.collision_approach_policy.reset()
            self.goal_start_pose = self.pose
            self.goal_has_moved = False
            self.slow_replan_issued_for_goal = False
            self.last_seen_goal_id = goal_id
            self.recovery_episode_progress.reset()
            self.recovery_episode_clear_publisher.publish(Bool(data=True))
            self.overlap_escape.reset_goal()
        self.active_goal_id = goal_id
        self.navigation_active = executing is not None
        if not self.navigation_active:
            self.slow_command_watchdog.suspend()

    def on_localization_state(self, message):
        self.localization_state = message.data

    def on_navigation_entry(self, message):
        phase = message.data.split(':', 1)[0]
        if message.data.endswith(':local_escape_complete'):
            # A completed, bounded maneuver is real progress; a new path
            # alone is not. Rearm only here so a second local minimum can be
            # handled without repeatedly replanning at the same stopped pose.
            self.slow_command_watchdog.reset()
            self.slow_replan_issued_for_goal = False
        if phase != self.entry_phase:
            if phase == 'LOCAL_ESCAPE' or self.entry_phase == 'LOCAL_ESCAPE':
                self.escape_origin = None
                self.escape_initial_lethal_count = None
                self.escape_initial_lethal_cells = None
                self.escape_initial_lethal_penetrations = None
                self.escape_last_pose = None
                self.escape_travelled = 0.0
                self.escape_clearance_seen = False
                self.last_escape_rejection_event = 0.0
        self.entry_phase = phase

    def on_route_available(self, message):
        self.route_available = message.data

    def on_replan_event(self, _message):
        if self.navigation_active:
            self.recovery_episode_progress.begin(self.distance_to_plan_goal())

    def reject_escape_candidate(self, reason):
        if self.entry_phase != 'LOCAL_ESCAPE':
            return
        now = time.monotonic()
        if now - self.last_escape_rejection_event < 0.25:
            return
        self.last_escape_rejection_event = now
        self.escape_rejection_publisher.publish(String(data=reason))

    def footprint_geometry(self):
        """The collision geometry arguments shared by every footprint check."""
        text = str(self.get_parameter('footprint').value)
        if text != getattr(self, 'footprint_text', None):
            self.footprint_outline = parse_footprint(text)
            self.footprint_text = text
        return {
            'length': float(self.get_parameter('footprint_length').value),
            'width': float(self.get_parameter('footprint_width').value),
            'padding': float(self.get_parameter('footprint_padding').value),
            'footprint': self.footprint_outline,
        }

    def _escape_map_state(self):
        """Bound how far a lethal start pose may travel before clearing."""
        geometry = self.footprint_geometry()
        limit = max(0.0, float(self.get_parameter(
            'escape_initial_clearance_distance').value))
        if self.escape_origin is None:
            penetrations = footprint_lethal_penetrations(
                self.costmap, self.pose, **geometry)
            if penetrations is None:
                return False, False
            self.escape_origin = self.pose
            self.escape_initial_lethal_penetrations = penetrations
            self.escape_initial_lethal_cells = frozenset(penetrations)
            self.escape_initial_lethal_count = len(penetrations)
            self.escape_last_pose = self.pose
            self.escape_travelled = 0.0
            self.escape_clearance_seen = not self.escape_initial_lethal_cells

        self.escape_travelled += math.hypot(
            self.pose[0] - self.escape_last_pose[0],
            self.pose[1] - self.escape_last_pose[1])
        self.escape_last_pose = self.pose
        if not self.escape_clearance_seen and self.escape_travelled > limit:
            return False, False

        penetrations = footprint_lethal_penetrations(
            self.costmap, self.pose, **geometry)
        cells = frozenset(penetrations) if penetrations is not None else None
        if (cells is None or not lethal_overlap_is_non_deepening(
                penetrations, self.escape_initial_lethal_penetrations,
                self.escape_initial_lethal_count)):
            return False, False
        if self.escape_clearance_seen and cells:
            return False, False
        if not cells:
            self.escape_clearance_seen = True
        return True, bool(cells)

    def run_overlap_escape(self, now):
        """Drive an overlap escape; True when it owns this cycle's output."""
        escape = self.overlap_escape
        if (not bool(self.get_parameter('overlap_escape_enabled').value) or
                not self.navigation_active or self.entry_phase == 'LOCAL_ESCAPE'):
            escape.cancel()
            return False
        geometry = self.footprint_geometry()
        limits = {
            'max_linear_acceleration': float(self.get_parameter('max_linear_acceleration').value),
            'max_angular_acceleration': float(self.get_parameter(
                'max_angular_acceleration').value),
            'max_linear_deceleration': float(self.get_parameter(
                'max_linear_deceleration').value),
            'max_angular_deceleration': float(self.get_parameter(
                'max_angular_deceleration').value),
        }
        cloud_configured = bool(str(self.get_parameter('safety_cloud_topic').value))
        cloud_fresh = (self.safety_cloud_points is not None and
                       now - self.safety_cloud_at <= float(self.get_parameter(
                           'safety_cloud_max_age').value))
        # Behind the robot the live cloud is the only fresh evidence: never back up blind.
        if cloud_configured and not cloud_fresh:
            if escape.active:
                escape.cancel()
                self.publisher.publish(Twist())
                self.report('overlap_escape_aborted')
                return True
            return False
        points = {
            'point_obstacles': self.safety_cloud_points if cloud_fresh else None,
            'point_padding': float(self.get_parameter('safety_cloud_point_padding').value),
        }
        if escape.active:
            if escape.travelled(self.pose) >= escape.distance - 1e-3:
                escape.cancel()
                self.braking_ramp.reset()
                self.publisher.publish(Twist())
                self.report('overlap_escape_complete')
                self.request_replan('overlap_escape_complete')
                return True
            if not command_is_safe(
                    self.costmap, self.pose, escape.command,
                    horizon=float(self.get_parameter('horizon').value),
                    step=float(self.get_parameter('step').value),
                    current_velocity=self.velocity,
                    response_latency=float(self.get_parameter('response_latency').value),
                    allow_initial_collision=True,
                    initial_collision_clearance_distance=escape.distance,
                    initial_collision_count=len(escape.penetrations),
                    initial_collision_penetrations=escape.penetrations,
                    recovery_origin=escape.origin, **geometry, **limits, **points):
                escape.cancel()
                self.braking_ramp.reset()
                self.publisher.publish(Twist())
                self.report('overlap_escape_aborted')
                self.request_replan('overlap_escape_aborted')
                return True
            self.braking_ramp.reset(escape.command)
            self.publisher.publish(twist_from(escape.command))
            self.report('overlap_escape')
            return True
        penetrations = footprint_lethal_penetrations(self.costmap, self.pose, **geometry)
        stopped = (math.hypot(self.velocity[0], self.velocity[1]) <
                   float(self.get_parameter('escape_stop_velocity').value) and
                   abs(self.velocity[2]) < 0.05)
        if not escape.ready(now, bool(penetrations), stopped):
            return False
        choice = choose_overlap_escape(
            self.costmap, self.pose,
            speed=float(self.get_parameter('overlap_escape_speed').value),
            maximum_distance=float(self.get_parameter('overlap_escape_max_distance').value),
            margin=float(self.get_parameter('overlap_escape_margin').value),
            **geometry, **limits, **points)
        if choice is None:
            escape.record_attempt(now)
            self.report('overlap_escape_blocked')
            return False
        command, distance = choice
        escape.start(now, self.pose, command, distance, penetrations)
        self.braking_ramp.reset(command)
        self.publisher.publish(twist_from(command))
        self.report('overlap_escape')
        self.get_logger().info(
            'Overlap escape: driving (%.3f, %.3f) m/s for %.2f m' % (
                command[0], command[1], distance))
        return True

    def manual_checked_command(self, now, message):
        """The command to send in manual mode, checked before it reaches the motors."""
        command = (message.linear.x, message.linear.y, message.angular.z)
        selected = getattr(self, 'selected_command', None)
        if now - getattr(self, 'selected_command_at', 0.0) > 0.15:
            selected = None
        if max(abs(value) for value in command) < 1e-4 and (
                selected is None or max(abs(value) for value in selected) < 1e-4):
            self.braking_ramp.reset()
            return (0.0, 0.0, 0.0), 'manual_passthrough'
        ready = (self.costmap is not None and self.pose is not None and
                 self.costmap.header.frame_id == 'odom' and
                 now - self.costmap_at <= 1.0 and now - self.pose_at <= 0.5)
        cloud_configured = bool(str(self.get_parameter('safety_cloud_topic').value))
        cloud_fresh = (self.safety_cloud_points is not None and
                       now - self.safety_cloud_at <= float(self.get_parameter(
                           'safety_cloud_max_age').value))
        if not ready or (cloud_configured and not cloud_fresh):
            self.braking_ramp.reset()
            return (0.0, 0.0, 0.0), 'manual_inputs_stale'
        costmap, live_only = self.manual_costmap()
        status, command = self._manual_checked(now, command, selected, costmap, cloud_fresh)
        return command, status + '_unlocalized' if live_only else status

    def _manual_checked(self, now, command, selected, costmap, cloud_fresh):
        geometry = self.footprint_geometry()
        arguments = {
            'horizon': float(self.get_parameter('horizon').value),
            'step': float(self.get_parameter('step').value),
            'current_velocity': self.velocity,
            'response_latency': float(self.get_parameter('response_latency').value),
            'max_linear_acceleration': float(self.get_parameter('max_linear_acceleration').value),
            'max_angular_acceleration': float(self.get_parameter(
                'max_angular_acceleration').value),
            'max_linear_deceleration': float(self.get_parameter(
                'max_linear_deceleration').value),
            'max_angular_deceleration': float(self.get_parameter(
                'max_angular_deceleration').value),
            'point_obstacles': self.safety_cloud_points if cloud_fresh else None,
            'point_padding': float(self.get_parameter('safety_cloud_point_padding').value),
            **geometry,
        }
        touching = bool(footprint_lethal_penetrations(costmap, self.pose, **geometry) or
                        footprint_point_penetrations(
                            self.pose, arguments['point_obstacles'],
                            point_padding=arguments['point_padding'], **geometry))
        if not touching and max(abs(value) for value in command) >= 1e-4:
            if command_is_safe(costmap, self.pose, command, **arguments):
                return 'manual_checked', self.braking_ramp.follow(now, command)
        if touching and selected is not None:
            clear = self.manual_clear_command(selected, arguments, costmap)
            if clear is not None:
                self.braking_ramp.reset(clear)
                return 'manual_direction_clear', clear
        moving = math.hypot(*self.braking_ramp.output[:2]) > 0.05
        if (moving and not touching and
                bool(self.get_parameter('blocked_braking_enabled').value) and
                command_is_safe(costmap, self.pose, (0.0, 0.0, 0.0),
                                **dict(arguments, horizon=0.0))):
            return 'manual_blocked_braking', self.braking_ramp.brake(now)
        self.braking_ramp.reset()
        return 'manual_blocked', (0.0, 0.0, 0.0)

    def manual_clear_command(self, selected, arguments, costmap=None):
        """The joystick command, capped, when it leads away from what the outline touches."""
        if not bool(self.get_parameter('manual_clear_override_enabled').value):
            return None
        speed = math.hypot(selected[0], selected[1])
        limit = float(self.get_parameter('manual_clear_max_speed').value)
        scale = min(1.0, limit / speed) if speed > 1e-9 else 1.0
        yaw_limit = float(self.get_parameter('manual_clear_max_yaw_speed').value)
        command = (selected[0] * scale, selected[1] * scale,
                   max(-yaw_limit, min(yaw_limit, selected[2])))
        if max(abs(value) for value in command) < 1e-4:
            return None
        if not command_is_safe(
                self.costmap if costmap is None else costmap, self.pose, command,
                **dict(arguments,
                       horizon=float(self.get_parameter('manual_clear_horizon').value),
                       allow_initial_collision=True,
                       initial_collision_clearance_distance=float(self.get_parameter(
                           'manual_clear_overlap_distance').value))):
            return None
        return command

    def distance_to_plan_goal(self):
        if self.plan_goal is None or self.pose is None:
            return None
        if self.plan_frame == 'odom':
            return math.hypot(self.pose[0] - self.plan_goal[0],
                              self.pose[1] - self.plan_goal[1])
        if self.plan_frame != 'map':
            return None
        try:
            transform = self.tf_buffer.lookup_transform('map', 'odom', Time())
        except Exception:
            return None
        translation = transform.transform.translation
        yaw = yaw_from_quaternion(transform.transform.rotation)
        map_x = translation.x + math.cos(yaw) * self.pose[0] - math.sin(yaw) * self.pose[1]
        map_y = translation.y + math.sin(yaw) * self.pose[0] + math.cos(yaw) * self.pose[1]
        return math.hypot(map_x - self.plan_goal[0], map_y - self.plan_goal[1])

    def report(self, status):
        if self.status != status:
            self.status = status
            self.status_publisher.publish(String(data=status))
            if (status in ('collision_approach', 'local_avoidance_wait',
                           'local_escape_candidate_check', 'overlap_escape',
                           'collision_candidate_verified') or
                    status.startswith('collision_candidate_scaled')):
                avoidance_state = 'LOCAL_AVOIDANCE'
            elif status == 'collision_replan_requested' or status.startswith(
                    'local_costmap_stop_replan'):
                avoidance_state = 'GLOBAL_REPLAN'
            elif status in ('waiting_for_costmap', 'invalid_command', 'local_costmap_stop'):
                avoidance_state = 'EMERGENCY_STOP'
            elif status == 'local_costmap_hold_wait_route':
                avoidance_state = 'HOLD_WAIT_ROUTE'
            else:
                avoidance_state = 'NORMAL'
            self.local_avoidance_publisher.publish(
                String(data=avoidance_state))
            self.get_logger().info('final command guard: %s' % status)

    def request_replan(self, reason):
        self.last_replan_at = time.monotonic()
        if self.navigation_active:
            self.recovery_episode_progress.begin(self.distance_to_plan_goal())
        self.replan_event_publisher.publish(String(data=reason))

    def update_recovery_episode_progress(self, command, safe):
        moving = math.hypot(command[0], command[1]) > 0.01
        cleared = self.recovery_episode_progress.update(
            time.monotonic(),
            self.distance_to_plan_goal(),
            safe=safe,
            following=(self.navigation_active and not self.manual and
                       self.entry_phase == 'FOLLOW'),
            moving=moving)
        if cleared:
            self.recovery_episode_clear_publisher.publish(Bool(data=True))
            self.get_logger().info(
                'Recovery episode cleared after sustained safe goal progress')

    def on_command(self, message):
        now = time.monotonic()
        self.command_at = now
        if not (math.isfinite(message.linear.x) and math.isfinite(message.linear.y) and
                math.isfinite(message.angular.z)):
            self.recovery_episode_progress.pause()
            self.braking_ramp.reset()
            self.publisher.publish(Twist())
            self.report('invalid_command')
            return
        if self.manual:
            self.blocked_corridor_policy.reset()
            self.recovery_episode_progress.pause()
            self.overlap_escape.cancel()
            command, status = self.manual_checked_command(now, message)
            self.publisher.publish(twist_from(command))
            self.report(status)
            return
        ready = (self.costmap is not None and self.pose is not None and
                 self.costmap.header.frame_id == 'odom' and
                 now - self.costmap_at <= 1.0 and now - self.pose_at <= 0.5)
        if not ready:
            self.slow_command_watchdog.suspend()
            self.blocked_corridor_policy.reset()
            self.recovery_episode_progress.pause()
            self.braking_ramp.reset()
            self.overlap_escape.cancel()
            self.publisher.publish(Twist())
            self.report('waiting_for_costmap')
            return
        if self.run_overlap_escape(now):
            return
        escape_active = self.entry_phase == 'LOCAL_ESCAPE'
        output_message = message
        command = (message.linear.x, message.linear.y, message.angular.z)
        requested = (self.selected_command if
                     now - self.selected_command_at <= 0.15 else None)
        collision_suppressed = False
        collision_transitioning = False
        rejection_reason = 'costmap_guard'
        safety_diagnostics = {}
        deadband_status = None
        collision_bypass_active = escape_active or self.entry_phase == 'FOLLOW'
        if collision_bypass_active and requested is not None:
            compressed = collision_monitor_suppressed(
                requested, command,
                self.get_parameter('collision_minimum_requested_speed').value,
                self.get_parameter('collision_compression_ratio').value,
                self.get_parameter('collision_minimum_requested_yaw_speed').value)
            intended = (self.intended_nav_command if
                        now - self.intended_nav_command_at <= 0.15 else None)
            direction_ready = (intended is not None and
                               command_direction_compatible(intended, requested))
            collision_suppressed = compressed and direction_ready
            collision_transitioning = compressed and not direction_ready
            if collision_suppressed:
                command = requested
                output_message = Twist()
                output_message.linear.x = command[0]
                output_message.linear.y = command[1]
                output_message.angular.z = command[2]
                rejection_reason = 'swept_safety_guard'
            else:
                self.collision_scale_search.reset()
        else:
            self.collision_scale_search.reset()
        if escape_active:
            speed = math.hypot(command[0], command[1])
            maximum = max(0.0, float(self.get_parameter('escape_max_speed').value))
            if abs(command[2]) > 1e-3:
                command = (0.0, 0.0, 0.0)
                output_message = Twist()
            elif speed > maximum and speed > 0.0:
                scale = maximum / speed
                command = (command[0] * scale, command[1] * scale, 0.0)
                output_message = Twist()
                output_message.linear.x = command[0]
                output_message.linear.y = command[1]
            escape_map_ok, lethal_start = self._escape_map_state()
        else:
            escape_map_ok, lethal_start = True, False

        collision_state = None
        if escape_active:
            if collision_suppressed:
                self.report('local_escape_candidate_check')
        else:
            collision_state = self.collision_approach_policy.update(
                now, requested, command, self.navigation_active)
        if collision_state == 'replan':
            self.slow_command_watchdog.suspend()
            self.recovery_episode_progress.pause()
            self.braking_ramp.reset()
            self.publisher.publish(Twist())
            self.request_replan('collision_approach')
            self.report('collision_replan_requested')
            return
        cloud_points = None
        stop_check_arguments = None
        cloud_configured = bool(str(self.get_parameter(
            'safety_cloud_topic').value))
        cloud_fresh = (self.safety_cloud_points is not None and
                       now - self.safety_cloud_at <= float(self.get_parameter(
                           'safety_cloud_max_age').value))
        if ((collision_suppressed and not cloud_fresh) or
                (escape_active and cloud_configured and not cloud_fresh)):
            safe = False
            rejection_reason = 'safety_cloud_stale'
        else:
            cloud_points = self.safety_cloud_points if cloud_fresh else None
            check_velocity = self.velocity
            # NavigationHeadingGate enters LOCAL_ESCAPE only after the same
            # stop threshold. Treat the simulator/controller's tiny residual
            # below that threshold as stopped; retain measured velocity above
            # it so the swept check still accounts for real braking distance.
            if escape_active and math.hypot(
                    check_velocity[0], check_velocity[1]) < float(
                        self.get_parameter('escape_stop_velocity').value):
                check_velocity = (0.0, 0.0, 0.0)
            safety_arguments = {
                'horizon': (max(
                    float(self.get_parameter('horizon').value),
                    float(self.get_parameter(
                        'collision_monitor_time_before_collision').value))
                    if collision_suppressed else
                    (float(self.get_parameter('horizon').value)
                     if bool(self.get_parameter('predictive_costmap_guard').value)
                     else 0.0)),
                'step': float(self.get_parameter('step').value),
                **self.footprint_geometry(),
                'current_velocity': check_velocity,
                'response_latency': float(self.get_parameter(
                    'response_latency').value),
                'max_linear_acceleration': float(self.get_parameter(
                    'max_linear_acceleration').value),
                'max_angular_acceleration': float(self.get_parameter(
                    'max_angular_acceleration').value),
                'max_linear_deceleration': float(self.get_parameter(
                    'max_linear_deceleration').value),
                'max_angular_deceleration': float(self.get_parameter(
                    'max_angular_deceleration').value),
                'allow_initial_collision': escape_active,
                'initial_collision_clearance_distance': float(self.get_parameter(
                    'escape_initial_clearance_distance').value),
                'initial_collision_count': (self.escape_initial_lethal_count
                                            if escape_active else None),
                'initial_collision_cells': (self.escape_initial_lethal_cells
                                           if escape_active else None),
                'initial_collision_penetrations': (
                    self.escape_initial_lethal_penetrations
                    if escape_active else None),
                'recovery_origin': (self.escape_origin if escape_active else None),
                'point_obstacles': cloud_points if collision_bypass_active else None,
                'point_padding': float(self.get_parameter(
                    'safety_cloud_point_padding').value),
            }
            safety_diagnostics = {}
            safety_arguments['diagnostics'] = safety_diagnostics
            # The same sweep model, for a stop from the measured velocity.
            stop_check_arguments = dict(safety_arguments, horizon=0.0, diagnostics=None)
            scaled_collision_candidate = None
            attempted_collision_candidate = None
            if collision_suppressed:
                safe = False
            else:
                safe = escape_map_ok and command_is_safe(
                    self.costmap, self.pose, command, **safety_arguments)
            deadband = float(self.get_parameter('module_speed_deadband').value)
            peak_module_speed = swerve_peak_module_speed(
                command,
                self.get_parameter('half_wheelbase').value,
                self.get_parameter('half_track').value)
            goal_distance = self.distance_to_plan_goal()
            floor_allowed = (
                bool(self.get_parameter('enable_minimum_speed_boost').value) and
                safe and not collision_suppressed and not escape_active and
                collision_state in (None, 'clear') and
                math.hypot(command[0], command[1]) > 1e-4 and
                self.navigation_active and self.route_available and
                self.entry_phase == 'FOLLOW' and cloud_fresh and
                goal_distance is not None and
                goal_distance > float(self.get_parameter(
                    'minimum_deadband_goal_distance').value))
            if floor_allowed and 0.0 < peak_module_speed < deadband:
                candidate = minimum_executable_swerve_command(
                    command, deadband,
                    self.get_parameter('half_wheelbase').value,
                    self.get_parameter('half_track').value,
                    self.get_parameter('minimum_executable_speed_margin').value,
                    self.get_parameter('maximum_deadband_boost').value)
                if candidate is None:
                    command = (0.0, 0.0, 0.0)
                    output_message = Twist()
                    deadband_status = 'deadband_command_too_small'
                else:
                    candidate_arguments = dict(safety_arguments)
                    candidate_arguments['horizon'] = max(
                        float(candidate_arguments['horizon']),
                        float(self.get_parameter(
                            'collision_monitor_time_before_collision').value))
                    candidate_diagnostics = {}
                    candidate_arguments['diagnostics'] = candidate_diagnostics
                    if command_is_safe(
                            self.costmap, self.pose, candidate,
                            **candidate_arguments):
                        command = candidate
                        output_message = Twist()
                        output_message.linear.x = command[0]
                        output_message.linear.y = command[1]
                        output_message.angular.z = command[2]
                        deadband_status = 'deadband_boosted_%.3f' % (
                            swerve_peak_module_speed(
                                candidate,
                                self.get_parameter('half_wheelbase').value,
                                self.get_parameter('half_track').value))
                    else:
                        command = (0.0, 0.0, 0.0)
                        output_message = Twist()
                        safe = False
                        rejection_reason = 'deadband_candidate_unsafe'
                        deadband_status = rejection_reason
                        safety_diagnostics = candidate_diagnostics
            if collision_suppressed and escape_map_ok:
                scaled_collision_candidate = (
                    self.collision_scale_search.next_candidate(command))
                if scaled_collision_candidate is not None:
                    candidate, scale = scaled_collision_candidate
                    attempted_collision_candidate = candidate
                    candidate_safe = command_is_safe(
                        self.costmap, self.pose, candidate, **safety_arguments)
                    self.collision_scale_search.record_result(
                        command, scale, candidate_safe)
                    if candidate_safe:
                        command = candidate
                        output_message = Twist()
                        output_message.linear.x = command[0]
                        output_message.linear.y = command[1]
                        output_message.angular.z = command[2]
                        safe = True
                    else:
                        scaled_collision_candidate = None
            if not safe and escape_active:
                if not escape_map_ok:
                    rejection_reason = 'escape_costmap_state'
                elif attempted_collision_candidate is not None and cloud_points is not None:
                    costmap_arguments = dict(safety_arguments)
                    costmap_arguments['point_obstacles'] = None
                    rejection_reason = (
                        'live_cloud_sweep'
                        if command_is_safe(
                            self.costmap, self.pose, attempted_collision_candidate,
                            **costmap_arguments)
                        else 'costmap_sweep')
                elif collision_suppressed and attempted_collision_candidate is None:
                    rejection_reason = 'no_safe_escape_speed'
                else:
                    rejection_reason = 'costmap_sweep'
                detail = safety_diagnostics.get('reason')
                if detail and rejection_reason.startswith('costmap_sweep'):
                    rejection_reason = detail if detail.startswith('live_cloud') else (
                        '%s:%s' % (rejection_reason, detail))
        braking = False
        if safe:
            if escape_active:
                self.braking_ramp.reset(command)
            else:
                ramped = self.braking_ramp.follow(now, command)
                if any(abs(a - b) > 1e-9 for a, b in zip(ramped, command)):
                    output_message = twist_from(ramped)
        else:
            # Only a costmap sweep blocked while moving ramps down; live-cloud,
            # start-overlap and deadband rejections keep the immediate stop.
            moving = math.hypot(*self.braking_ramp.output[:2]) > 0.05
            braking = (not escape_active and not collision_suppressed and
                       deadband_status is None and moving and
                       str(safety_diagnostics.get('reason', '')).startswith('lethal_sweep') and
                       stop_check_arguments is not None and
                       bool(self.get_parameter('blocked_braking_enabled').value) and
                       command_is_safe(self.costmap, self.pose, (0.0, 0.0, 0.0),
                                       **stop_check_arguments))
            if braking:
                output_message = twist_from(self.braking_ramp.brake(now))
            else:
                self.braking_ramp.reset()
        self.publisher.publish(output_message if (safe or braking) else Twist())
        if not safe:
            if safety_diagnostics and now - self.collision_detail_at >= 0.2:
                self.collision_detail_at = now
                detail_message = String()
                detail_message.data = json.dumps({
                    **safety_diagnostics, 'command': command, 'current_pose': self.pose,
                    'braking': braking,
                    'map_frame': self.costmap.header.frame_id if self.costmap else None,
                    'layer_source': 'merged_costmap_unattributed'}, separators=(',', ':'))
                self.collision_detail_publisher.publish(detail_message)
            self.update_recovery_episode_progress(command, safe=False)
            if escape_active and not collision_transitioning:
                self.reject_escape_candidate(rejection_reason)
            # Veto only this candidate. A safe lateral or reverse command is
            # evaluated on the next cycle without waiting for a release latch.
            attempt = self.blocked_corridor_policy.update(now, True)
            if attempt is not None:
                self.request_replan('local_costmap_blocked')
                self.report('local_costmap_stop_replan_%d' % attempt)
            else:
                self.report(deadband_status or 'local_avoidance_wait')
            return
        self.blocked_corridor_policy.update(now, False)
        if collision_suppressed:
            self.slow_command_watchdog.suspend()
            self.update_recovery_episode_progress(command, safe=False)
            if scaled_collision_candidate is None:
                self.report('collision_candidate_verified')
            else:
                self.report('collision_candidate_scaled_%.2f' %
                            scaled_collision_candidate[1])
            return
        if collision_state == 'approach':
            # The local dynamic layer is current-frame only. Keep MPPI active
            # while Collision Monitor decelerates so it can replace the
            # blocked command with a lateral, diagonal, or yawing escape.
            self.slow_command_watchdog.suspend()
            self.update_recovery_episode_progress(command, safe=False)
            self.report('collision_approach')
            return
        self.update_recovery_episode_progress(command, safe=True)
        if now - self.last_progress_check >= 0.20:
            self.last_progress_check = now
            active = slow_watchdog_eligible(
                safe, self.navigation_active, self.route_available,
                self.slow_replan_issued_for_goal, self.manual,
                self.entry_phase, self.localization_state)
            if self.slow_command_watchdog.update(
                    now, self.pose, command,
                    active, self.distance_to_plan_goal() if active else None):
                self.slow_replan_issued_for_goal = True
                self.request_replan('slow_progress')
                self.report('slow_command_replan')
                return
        self.report(deadband_status or ('clear' if safe else 'local_costmap_stop'))

    def on_watchdog(self):
        if time.monotonic() - self.command_at > 0.30:
            self.recovery_episode_progress.pause()
            self.braking_ramp.reset()
            self.publisher.publish(Twist())
            if time.monotonic() - self.selected_command_at <= 0.30:
                self.report('collision_monitor_output_timeout')
            else:
                self.report('command_source_timeout')


def main():
    rclpy.init()
    node = NavigationCostmapGuard()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
