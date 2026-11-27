"""Publish a continuous map->odom TF from RTAB-Map's reported correction."""

import math

import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped, TransformStamped
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rtabmap_msgs.msg import Info
from std_msgs.msg import Bool, String
from tf2_ros import TransformBroadcaster

from .policy import (
    CorrectionLayerHandshake, CorrectionSettler, OdometryConsistencyGate, advance_damped_se2,
    RecentEstimateMedian, correction_requires_barrier, normalize_angle)


def yaw_from_quaternion(quaternion):
    return math.atan2(
        2.0 * (quaternion.w * quaternion.z + quaternion.x * quaternion.y),
        1.0 - 2.0 * (quaternion.y * quaternion.y + quaternion.z * quaternion.z),
    )


def quaternion_from_yaw(yaw):
    return math.sin(yaw * 0.5), math.cos(yaw * 0.5)


class MapOdomSmoother(Node):
    """Continuously present correct global corrections without pose jumps."""

    def __init__(self):
        super().__init__('rtabmap_map_odom_smoother')
        self.declare_parameter('map_frame', 'map')
        self.declare_parameter('odom_frame', 'odom')
        self.declare_parameter('input_topic', '/rtabmap/info')
        self.declare_parameter('publish_frequency', 30.0)
        self.declare_parameter('response_frequency', 3.0)
        self.declare_parameter('max_linear_correction_speed', 0.10)
        self.declare_parameter('max_angular_correction_speed', math.radians(6.0))
        self.declare_parameter('max_linear_correction_acceleration', 0.10)
        self.declare_parameter('max_angular_correction_acceleration', math.radians(6.0))
        # During an active goal, a verified RTAB-Map correction must settle
        # before the controller sees a materially different map pose for
        # several seconds. These limits remain continuous, but remove the
        # long scan/map mismatch caused by the conservative idle profile.
        self.declare_parameter('navigation_linear_correction_speed', 0.35)
        self.declare_parameter('navigation_angular_correction_speed', math.radians(25.0))
        self.declare_parameter('navigation_linear_correction_acceleration', 0.70)
        self.declare_parameter('navigation_angular_correction_acceleration', math.radians(60.0))
        self.declare_parameter('correction_position_tolerance', 0.02)
        self.declare_parameter('correction_yaw_tolerance', math.radians(1.5))
        self.declare_parameter('full_barrier_translation_threshold', 0.25)
        self.declare_parameter('full_barrier_yaw_threshold', math.radians(8.0))
        self.declare_parameter('correction_settle_duration', 0.30)
        self.declare_parameter('correction_linear_velocity_tolerance', 0.01)
        self.declare_parameter('correction_angular_velocity_tolerance', math.radians(0.5))
        self.declare_parameter(
            'correction_active_topic', '/rtabmap/localization_correction_active')
        self.declare_parameter(
            'correction_request_topic', '/rtabmap/localization_correction_request')
        self.declare_parameter(
            'correction_layer_status_topic', '/rtabmap/global_obstacle_layer_status')
        # The first accepted global match is an initialization event, not a
        # normal tracking correction.  Bring it in quickly, but still with a
        # bounded acceleration so RViz/Nav2 do not see a discontinuous TF.
        self.declare_parameter('bootstrap_linear_correction_speed', 2.0)
        self.declare_parameter('bootstrap_angular_correction_speed', math.radians(30.0))
        self.declare_parameter('bootstrap_linear_correction_acceleration', 1.0)
        self.declare_parameter('bootstrap_angular_correction_acceleration', math.radians(60.0))
        self.declare_parameter('bootstrap_position_tolerance', 0.01)
        self.declare_parameter('bootstrap_yaw_tolerance', math.radians(1.0))
        # RTAB-Map's accepted loop/proximity constraint is already a
        # geometric acceptance. Requiring the next Info frame added roughly
        # one full registration period of visible map/point-cloud lag.
        self.declare_parameter('candidate_confirmation_count', 1)
        self.declare_parameter('candidate_confirmation_linear_tolerance', 0.12)
        self.declare_parameter('candidate_confirmation_angular_tolerance', math.radians(5.0))
        self.declare_parameter('candidate_confirmation_timeout', 3.0)
        # Median of the last accepted estimates within the horizon; 1 applies each as is.
        self.declare_parameter('estimate_median_window', 1)
        self.declare_parameter('estimate_median_horizon', 8.0)
        self.declare_parameter('navigation_enabled_topic', '/rtabmap/navigation_enabled')
        # Odometry vets each estimate (see OdometryConsistencyGate): map->odom may only
        # have drifted by what the motion since the last trusted estimate explains.
        self.declare_parameter('odometry_gate_enabled', True)
        self.declare_parameter('odometry_topic', '/odom_fused')
        self.declare_parameter('gate_base_linear', 0.20)
        self.declare_parameter('gate_base_yaw', math.radians(4.0))
        self.declare_parameter('gate_linear_per_meter', 0.05)
        self.declare_parameter('gate_yaw_per_meter', math.radians(1.0))
        self.declare_parameter('gate_linear_per_radian', 0.02)
        self.declare_parameter('gate_yaw_per_radian', 0.03)
        self.declare_parameter('gate_relocalize_count', 5)
        self.declare_parameter('gate_relocalize_window', 30.0)
        self.declare_parameter('gate_agreement_linear', 0.08)
        self.declare_parameter('gate_agreement_yaw', math.radians(2.0))
        self.declare_parameter('gate_relocalize_min_travel', 0.30)
        self.declare_parameter('gate_relocalize_min_rotation', math.radians(15.0))
        self.declare_parameter('gate_recovery_count', 3)

        self.map_frame = self.get_parameter('map_frame').value
        self.odom_frame = self.get_parameter('odom_frame').value
        self.linear_speed = float(self.get_parameter('max_linear_correction_speed').value)
        self.angular_speed = float(self.get_parameter('max_angular_correction_speed').value)
        self.linear_acceleration = float(
            self.get_parameter('max_linear_correction_acceleration').value)
        self.angular_acceleration = float(
            self.get_parameter('max_angular_correction_acceleration').value)
        self.navigation_linear_speed = float(
            self.get_parameter('navigation_linear_correction_speed').value)
        self.navigation_angular_speed = float(
            self.get_parameter('navigation_angular_correction_speed').value)
        self.navigation_linear_acceleration = float(
            self.get_parameter('navigation_linear_correction_acceleration').value)
        self.navigation_angular_acceleration = float(
            self.get_parameter('navigation_angular_correction_acceleration').value)
        self.correction_position_tolerance = float(
            self.get_parameter('correction_position_tolerance').value)
        self.correction_yaw_tolerance = float(
            self.get_parameter('correction_yaw_tolerance').value)
        self.full_barrier_translation_threshold = float(
            self.get_parameter('full_barrier_translation_threshold').value)
        self.full_barrier_yaw_threshold = float(
            self.get_parameter('full_barrier_yaw_threshold').value)
        self.correction_settle_duration = float(
            self.get_parameter('correction_settle_duration').value)
        self.correction_linear_velocity_tolerance = float(
            self.get_parameter('correction_linear_velocity_tolerance').value)
        self.correction_angular_velocity_tolerance = float(
            self.get_parameter('correction_angular_velocity_tolerance').value)
        self.bootstrap_linear_speed = float(
            self.get_parameter('bootstrap_linear_correction_speed').value)
        self.bootstrap_angular_speed = float(
            self.get_parameter('bootstrap_angular_correction_speed').value)
        self.bootstrap_linear_acceleration = float(
            self.get_parameter('bootstrap_linear_correction_acceleration').value)
        self.bootstrap_angular_acceleration = float(
            self.get_parameter('bootstrap_angular_correction_acceleration').value)
        self.bootstrap_position_tolerance = float(
            self.get_parameter('bootstrap_position_tolerance').value)
        self.bootstrap_yaw_tolerance = float(
            self.get_parameter('bootstrap_yaw_tolerance').value)
        self.candidate_confirmation_count = max(
            1, int(self.get_parameter('candidate_confirmation_count').value))
        self.candidate_confirmation_linear_tolerance = float(
            self.get_parameter('candidate_confirmation_linear_tolerance').value)
        self.candidate_confirmation_angular_tolerance = float(
            self.get_parameter('candidate_confirmation_angular_tolerance').value)
        self.candidate_confirmation_timeout = float(
            self.get_parameter('candidate_confirmation_timeout').value)
        self.response_frequency = float(self.get_parameter('response_frequency').value)
        frequency = float(self.get_parameter('publish_frequency').value)
        if frequency <= 0.0:
            raise ValueError('publish_frequency must be positive')

        # RTAB-Map's StartAtOrigin convention is map == odom until the first
        # accepted localization correction. Publishing it immediately lets
        # Nav2 create costmaps while RTAB-Map acquires a match.
        self.target = (0.0, 0.0, 0.0)
        self.current = self.target
        self.velocity = (0.0, 0.0, 0.0)
        self.received_target = False
        self.first_match_received = False
        self.bootstrap_active = False
        self.pending_initial_acceptance = False
        self.pending_correction_acceptance = False
        self.pending_transform_settled = False
        self.pending_transform_settled_at = None
        self.correction_resume_requested = False
        self.correction_active = False
        self.waiting_for_navigation_stop = False
        self.correction_use_navigation_profile = False
        self.correction_handshake = CorrectionLayerHandshake()
        self.correction_settler = CorrectionSettler(
            self.correction_position_tolerance, self.correction_yaw_tolerance,
            self.correction_linear_velocity_tolerance,
            self.correction_angular_velocity_tolerance,
            self.correction_settle_duration)
        self.bootstrap_settler = CorrectionSettler(
            self.bootstrap_position_tolerance, self.bootstrap_yaw_tolerance,
            self.correction_linear_velocity_tolerance,
            self.correction_angular_velocity_tolerance,
            self.correction_settle_duration)
        self.candidate = None
        self.candidate_count = 0
        self.candidate_time = None
        self.estimate_median = RecentEstimateMedian(
            self.get_parameter('estimate_median_window').value,
            self.get_parameter('estimate_median_horizon').value)
        self.gate_enabled = bool(self.get_parameter('odometry_gate_enabled').value)
        self.gate = OdometryConsistencyGate(**{
            key: self.get_parameter('gate_' + key).value for key in (
                'base_linear', 'base_yaw', 'linear_per_meter', 'yaw_per_meter',
                'linear_per_radian', 'yaw_per_radian', 'relocalize_count',
                'relocalize_window', 'agreement_linear', 'agreement_yaw',
                'relocalize_min_travel', 'relocalize_min_rotation', 'recovery_count')})
        self.odometry_pose = None
        self.odometry_path = 0.0
        self.odometry_rotation = 0.0
        self.gate_held_since = None
        self.navigation_enabled = False
        self.last_update = self.get_clock().now()
        self.correction_request_last_sent = 0.0
        self.broadcaster = TransformBroadcaster(self)
        self.accepted_publisher = self.create_publisher(
            String, '/rtabmap/localization_accepted', 2)
        self.correction_state_publisher = self.create_publisher(
            String, '/rtabmap/localization_correction_state', 2)
        self.correction_safe_publisher = self.create_publisher(
            Bool, '/rtabmap/localization_correction_safe', 2)
        self.correction_active_publisher = self.create_publisher(
            Bool, self.get_parameter('correction_active_topic').value, 2)
        self.correction_request_publisher = self.create_publisher(
            String, self.get_parameter('correction_request_topic').value, 2)
        self.gate_publisher = self.create_publisher(String, '/rtabmap/localization_match_gate', 2)
        self.create_subscription(Info, self.get_parameter('input_topic').value, self.on_info, 2)
        self.create_subscription(
            Odometry, self.get_parameter('odometry_topic').value, self.on_odometry, 10)
        # An operator or global relocalization moves the pose on purpose, often while
        # the robot stands still: the next estimate is trusted as at start-up.
        self.create_subscription(
            PoseWithCovarianceStamped, '/initialpose', self.on_relocalization_request, 2)
        self.create_subscription(
            String, '/rtabmap/global_scan_localization', self.on_global_scan_localization, 2)
        self.create_subscription(
            Bool, self.get_parameter('navigation_enabled_topic').value,
            self.on_navigation_enabled, 2)
        self.create_subscription(
            String, self.get_parameter('correction_layer_status_topic').value,
            self.on_correction_layer_status, 2)
        self.create_timer(1.0 / frequency, self.publish_transform)

    def on_odometry(self, message):
        pose = message.pose.pose
        current = (pose.position.x, pose.position.y, yaw_from_quaternion(pose.orientation))
        if self.odometry_pose is not None:
            self.odometry_path += math.hypot(
                current[0] - self.odometry_pose[0], current[1] - self.odometry_pose[1])
            self.odometry_rotation += abs(normalize_angle(current[2] - self.odometry_pose[2]))
        self.odometry_pose = current

    def on_relocalization_request(self, _message):
        self.gate.reset()
        self.gate_held_since = None

    def on_global_scan_localization(self, message):
        if message.data == 'accepted':
            self.gate.reset()
            self.gate_held_since = None

    def on_navigation_enabled(self, message):
        self.navigation_enabled = message.data
        if self.pending_correction_acceptance and not message.data:
            self.waiting_for_navigation_stop = False

    def on_correction_layer_status(self, message):
        if self.correction_handshake.observe(message.data):
            self.get_logger().info('Global obstacle layer status: %s' % message.data)

    def _start_correction(self, target, wait_for_navigation_stop):
        sequence = self.correction_handshake.begin()
        self.correction_safe_publisher.publish(Bool(data=False))
        self.correction_active = True
        self.correction_active_publisher.publish(Bool(data=True))
        self.correction_state_publisher.publish(String(data='active'))
        self.correction_request_publisher.publish(String(data='start:%d' % sequence))
        self.correction_request_last_sent = self.get_clock().now().nanoseconds / 1e9
        self.waiting_for_navigation_stop = (
            wait_for_navigation_stop and self.navigation_enabled)
        self.correction_use_navigation_profile = (
            wait_for_navigation_stop and self.navigation_enabled)
        self.pending_transform_settled = False
        self.pending_transform_settled_at = None
        self.correction_resume_requested = False
        self.correction_settler.reset()
        self.bootstrap_settler.reset()
        self.target = target

    @staticmethod
    def _target_differs(first, second, position_tolerance, yaw_tolerance):
        return (
            math.hypot(first[0] - second[0], first[1] - second[1]) >
            position_tolerance or
            abs(normalize_angle(first[2] - second[2])) > yaw_tolerance)

    def on_info(self, message):
        transform = message.odom_cache.map_to_odom
        values = (
            transform.translation.x,
            transform.translation.y,
            yaw_from_quaternion(transform.rotation),
        )
        if not all(math.isfinite(value) for value in values):
            self.get_logger().warning('Ignoring non-finite RTAB-Map map_to_odom target')
            return
        stats = dict(zip(message.stats_keys, message.stats_values))
        # RTAB-Map reports two kinds of accepted geometric constraints in
        # Info. A global loop closure has ``loop_closure_id`` (or the matching
        # statistic), while a scan-based proximity registration has
        # ``proximity_detection_id``. The latter is set only after RTAB-Map
        # has successfully added the local-space link, so it is valid
        # map->odom evidence too. Ignoring it held Nav2 at the origin after a
        # successful LiDAR-seeded relocalization.
        accepted_match = (
            message.loop_closure_id > 0 or
            message.proximity_detection_id > 0 or
            stats.get('Loop/Accepted_hypothesis_id/', 0.0) > 0.0)
        rejected_match = (
            stats.get('Loop/RejectedHypothesis', 0.0) > 0.0 and
            not accepted_match)
        # A proximity/visual detection is only a candidate.  RTAB-Map reports
        # its map->odom estimate in every Info message, including rejected
        # hypotheses.  Consuming those estimates would make RViz jump toward
        # geometrically invalid poses.  Between accepted global constraints,
        # odom->base_link carries the robot motion while map->odom stays put.
        if rejected_match:
            self.candidate = None
            self.candidate_count = 0
            self.get_logger().warning(
                'RTAB-Map rejected the current localization hypothesis; holding map->odom',
                throttle_duration_sec=2.0)
            return
        now = self.get_clock().now().nanoseconds / 1e9
        if self.candidate is None:
            if not accepted_match:
                return
            # An accepted RTAB-Map constraint is the current localization
            # observation. The optional count remains available for maps that
            # deliberately trade response time for an additional check.
            self.candidate = values
            self.candidate_count = 1
            self.candidate_time = now
            if self.candidate_confirmation_count > 1:
                return

        if now - self.candidate_time > self.candidate_confirmation_timeout:
            self.get_logger().warning(
                'RTAB-Map localization candidate timed out before confirmation')
            self.candidate = None
            self.candidate_count = 0
            if accepted_match:
                self.candidate = values
                self.candidate_count = 1
                self.candidate_time = now
            return

        linear_delta = math.hypot(values[0] - self.candidate[0], values[1] - self.candidate[1])
        angular_delta = abs(normalize_angle(values[2] - self.candidate[2]))
        if (linear_delta > self.candidate_confirmation_linear_tolerance or
                angular_delta > self.candidate_confirmation_angular_tolerance):
            self.get_logger().warning(
                'RTAB-Map localization candidate rejected: '
                f'{linear_delta:.3f}m, {math.degrees(angular_delta):.1f} deg disagreement')
            self.candidate = None
            self.candidate_count = 0
            if accepted_match:
                # Start a new candidate only when RTAB-Map explicitly accepts
                # this different pose. A plain Info drift never creates one.
                self.candidate = values
                self.candidate_count = 1
                self.candidate_time = now
            return

        else:
            self.candidate_count += 1
            if self.candidate_count < self.candidate_confirmation_count:
                return

        # Successive matches in an open space jump between map nodes; act on
        # the median of the recent ones so one jump neither stops navigation
        # nor keeps moving the target of a correction that is settling.
        estimate = self.candidate
        self.candidate = None
        self.candidate_count = 0
        if (self.gate_enabled and self.first_match_received and not self.bootstrap_active and
                not self.pending_initial_acceptance and self.odometry_pose is not None):
            decision, value = self.gate.observe(
                now, estimate, self.target, self.odometry_path, self.odometry_rotation)
            self.gate_publisher.publish(String(data=decision))
            if decision == 'held':
                # map->odom stays put; odom->base_link (EKF) carries the robot.
                self.estimate_median.clear()
                if self.gate_held_since is None:
                    self.gate_held_since = now
                self.get_logger().info(
                    'Holding map->odom: RTAB-Map estimate %.2f m from the trusted one, beyond '
                    'what odometry explains; following odometry' % value,
                    throttle_duration_sec=2.0)
                return
            if decision in ('relocalize', 'recovered'):
                self.estimate_median.clear()
                estimate = value
                self.get_logger().info(
                    'map->odom %s after %.1f s on odometry' % (
                        'relocalized from agreeing matches over motion' if decision == 'relocalize'
                        else 'recovered', now - (self.gate_held_since or now)))
            self.gate_held_since = None
        accepted_values = self.estimate_median.add(now, estimate)
        if self.odometry_pose is not None:
            self.gate.trust(self.odometry_path, self.odometry_rotation)
        if self.bootstrap_active:
            if self._target_differs(
                    accepted_values, self.target,
                    self.bootstrap_position_tolerance, self.bootstrap_yaw_tolerance):
                self.target = accepted_values
                self.bootstrap_settler.reset()
            return
        if self.pending_initial_acceptance:
            if self._target_differs(
                    accepted_values, self.target,
                    self.bootstrap_position_tolerance, self.bootstrap_yaw_tolerance):
                if self.pending_transform_settled:
                    self.bootstrap_active = True
                    self._start_correction(accepted_values, wait_for_navigation_stop=False)
                else:
                    self.target = accepted_values
                    self.bootstrap_settler.reset()
            return
        if not self.first_match_received:
            self.first_match_received = True
            self.bootstrap_active = True
            self.pending_initial_acceptance = True
            self._start_correction(accepted_values, wait_for_navigation_stop=False)
            self.get_logger().info(
                'Confirmed first RTAB-Map match; bootstrapping map->odom before Nav2 starts')
            return

        if self.pending_correction_acceptance:
            if self._target_differs(
                    accepted_values, self.target,
                    self.correction_position_tolerance, self.correction_yaw_tolerance):
                if self.pending_transform_settled:
                    self._start_correction(accepted_values, wait_for_navigation_stop=True)
                else:
                    self.target = accepted_values
                    self.correction_settler.reset()
            return

        if self._target_differs(
                accepted_values, self.current,
                self.correction_position_tolerance, self.correction_yaw_tolerance):
            if not correction_requires_barrier(
                    self.current, accepted_values,
                    self.full_barrier_translation_threshold,
                    self.full_barrier_yaw_threshold):
                self.target = accepted_values
                self.received_target = True
                self.accepted_publisher.publish(String(data='accepted'))
                self.correction_safe_publisher.publish(Bool(data=True))
                self.correction_state_publisher.publish(String(data='minor'))
                self.get_logger().info(
                    'Blending accepted minor map->odom correction without pausing navigation',
                    throttle_duration_sec=2.0)
                return
            self.pending_correction_acceptance = True
            self._start_correction(accepted_values, wait_for_navigation_stop=True)
            self.get_logger().info(
                'Accepted large map->odom correction; waiting for navigation hold and stable transform')
        else:
            # Keep sub-threshold map->odom noise out of the transform. It
            # accumulates against the held pose and triggers the full barrier
            # once the correction is materially large enough.
            self.accepted_publisher.publish(String(data='accepted'))
            self.correction_safe_publisher.publish(Bool(data=True))
            if not self.received_target:
                self.received_target = True
                self.get_logger().info('Receiving RTAB-Map map->odom corrections from Info')

    def _mark_transform_settled(self, now):
        self.current = self.target
        self.velocity = (0.0, 0.0, 0.0)
        self.bootstrap_active = False
        self.pending_transform_settled = True
        self.pending_transform_settled_at = now.nanoseconds / 1e9
        self.correction_settler.reset()
        self.get_logger().info(
            'map->odom transform settled; waiting for a fresh global obstacle cloud')

    def _complete_correction(self):
        self.pending_initial_acceptance = False
        self.pending_correction_acceptance = False
        self.pending_transform_settled = False
        self.pending_transform_settled_at = None
        self.correction_resume_requested = False
        self.correction_active = False
        self.correction_use_navigation_profile = False
        self.correction_active_publisher.publish(Bool(data=False))
        self.correction_state_publisher.publish(String(data='settled'))
        self.accepted_publisher.publish(String(data='accepted'))
        self.correction_safe_publisher.publish(Bool(data=True))
        self.correction_handshake.finish()
        self.received_target = True
        self.get_logger().info(
            'RTAB-Map correction and global obstacle cloud are ready; navigation may resume')

    def publish_transform(self):
        now = self.get_clock().now()
        dt = min(0.1, max(0.0, (now - self.last_update).nanoseconds / 1e9))
        self.last_update = now
        if self.bootstrap_active:
            linear_speed = self.bootstrap_linear_speed
            angular_speed = self.bootstrap_angular_speed
            linear_acceleration = self.bootstrap_linear_acceleration
            angular_acceleration = self.bootstrap_angular_acceleration
        elif self.navigation_enabled or self.correction_use_navigation_profile:
            linear_speed = self.navigation_linear_speed
            angular_speed = self.navigation_angular_speed
            linear_acceleration = self.navigation_linear_acceleration
            angular_acceleration = self.navigation_angular_acceleration
        else:
            linear_speed = self.linear_speed
            angular_speed = self.angular_speed
            linear_acceleration = self.linear_acceleration
            angular_acceleration = self.angular_acceleration

        can_advance = (
            not self.correction_active or
            (not self.waiting_for_navigation_stop and
             self.correction_handshake.can_move_transform and
             not self.pending_transform_settled))
        can_advance = can_advance and not self.pending_transform_settled
        if can_advance:
            self.current, self.velocity = advance_damped_se2(
                self.current, self.velocity, self.target, self.response_frequency,
                linear_speed, angular_speed, linear_acceleration, angular_acceleration, dt)
        else:
            self.velocity = (0.0, 0.0, 0.0)

        if (self.bootstrap_active and not self.pending_transform_settled and
                can_advance):
            position_error = math.hypot(
                self.target[0] - self.current[0], self.target[1] - self.current[1])
            yaw_error = abs(normalize_angle(self.target[2] - self.current[2]))
            if self.bootstrap_settler.update(
                    now.nanoseconds / 1e9, position_error, yaw_error,
                    math.hypot(self.velocity[0], self.velocity[1]), abs(self.velocity[2])):
                self._mark_transform_settled(now)

        if (self.pending_correction_acceptance and
                not self.pending_transform_settled and can_advance):
            position_error = math.hypot(
                self.target[0] - self.current[0], self.target[1] - self.current[1])
            yaw_error = abs(normalize_angle(self.target[2] - self.current[2]))
            if self.correction_settler.update(
                    now.nanoseconds / 1e9, position_error, yaw_error,
                    math.hypot(self.velocity[0], self.velocity[1]), abs(self.velocity[2])):
                self._mark_transform_settled(now)

        message = TransformStamped()
        message.header.stamp = now.to_msg()
        message.header.frame_id = self.map_frame
        message.child_frame_id = self.odom_frame
        message.transform.translation.x = self.current[0]
        message.transform.translation.y = self.current[1]
        message.transform.translation.z = 0.0
        message.transform.rotation.z, message.transform.rotation.w = quaternion_from_yaw(self.current[2])
        self.broadcaster.sendTransform(message)

        if (self.pending_transform_settled and
                not self.correction_resume_requested and
                now.nanoseconds / 1e9 - self.pending_transform_settled_at >= 0.10):
            request = self.correction_handshake.resume_request()
            if request is not None:
                self.correction_resume_requested = True

        request = self.correction_handshake.pending_request
        now_seconds = now.nanoseconds / 1e9
        if request is not None and now_seconds - self.correction_request_last_sent >= 0.25:
            self.correction_request_publisher.publish(String(data=request))
            self.correction_request_last_sent = now_seconds

        if self.pending_transform_settled and self.correction_handshake.can_finish:
            self._complete_correction()

        self.correction_active_publisher.publish(Bool(data=self.correction_active))


def main():
    rclpy.init()
    node = MapOdomSmoother()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
