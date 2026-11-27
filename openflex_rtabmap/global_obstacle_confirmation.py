"""Publish only persistent LiDAR obstacle voxels for global replanning."""

from copy import copy
from collections import deque
import threading
import time

import numpy as np
import rclpy
from scipy.spatial import cKDTree
from action_msgs.msg import GoalStatus, GoalStatusArray
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from nav2_msgs.msg import Costmap
from nav2_msgs.srv import ClearEntireCostmap
from nav_msgs.msg import OccupancyGrid
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import String
from tf2_ros import Buffer, TransformException, TransformListener


_VOXEL_KEY_BIAS = 1 << 20
_VOXEL_KEY_MAX = 1 << 20


def same_beam_ghost_mask(relative, candidates, max_range, surface_range, near_range,
                         far_range, near_cone, far_cone, near_gap, far_gap, min_support):
    """Mark close returns that lie in front of a close surface along the same beam.

    relative holds points relative to the LiDAR. A beam cannot come back from a point
    and also from a solid surface farther along the same direction, yet a dark surface
    within ~0.5 m makes the MID-360 report extra returns between itself and that
    surface (navigation_session_20261112_132803: a tail down to 0.10 m in front of a
    black box, inside the chassis outline; 110245: 2-10 cm in front of a dark object;
    145036: scattered returns ~0.12 m away, 10-15 deg beside a box face).

    A candidate closer than max_range is marked when at least min_support candidates
    within its cone lie at least its gap farther but within surface_range. Cone and gap
    are graded with range: near_cone/near_gap up to near_range, far_cone/far_gap from
    far_range, linear in between. The closer the surface, the closer and the more
    sideways its ghosts sit; farther out, a real object's own returns sit 1-3 deg and
    2 cm apart, so the gap must be wide there (a black suitcase 0.21-0.50 m away is
    never marked with 5 cm beyond 0.25 m). Only a surface within surface_range counts,
    so a thin object in front of a far wall is kept, and a marked point always lies in
    front of a surface that is kept.
    """
    ghost = np.zeros(len(relative), dtype=bool)
    if max_range <= 0.0 or not np.any(candidates):
        return ghost
    ranges = np.linalg.norm(relative, axis=1)
    near = np.flatnonzero(candidates & (ranges < max_range))
    surface = np.flatnonzero(candidates & (ranges < surface_range))
    if len(near) == 0 or len(surface) < min_support:
        return ghost
    directions = relative / np.maximum(ranges, 1e-9)[:, None]
    surface_directions = directions[surface]
    surface_ranges = ranges[surface]
    span = max(far_range - near_range, 1e-9)
    for start in range(0, len(near), 256):
        chunk = near[start:start + 256]
        t = np.clip((ranges[chunk] - near_range) / span, 0.0, 1.0)
        cosine = np.cos(near_cone + t * (far_cone - near_cone))
        gap = near_gap + t * (far_gap - near_gap)
        aligned = directions[chunk] @ surface_directions.T >= cosine[:, None]
        behind = surface_ranges[None, :] >= (ranges[chunk] + gap)[:, None]
        ghost[chunk] = np.count_nonzero(aligned & behind, axis=1) >= min_support
    return ghost


def graded_support_mask(relative, candidates, radius_min, radius_ratio, radius_max,
                        step_ranges, step_neighbors):
    """Keep candidates with enough candidate neighbours within a range-graded radius.

    relative holds points relative to the LiDAR. The radius is
    clip(radius_ratio * range, radius_min, radius_max); the neighbours needed are
    step_neighbors[i] below step_ranges[i] and step_neighbors[-1] beyond the last.
    Applied at every range after the same-beam ghost filter, whose survivors are left
    sparse: with 3 cm / 4 neighbours near the LiDAR 97 % of them go, while a box face
    and a black suitcase lose 2-4 % of their points (edges) and stay whole.
    """
    keep = np.zeros(len(relative), dtype=bool)
    indices = np.flatnonzero(candidates)
    if len(indices) == 0:
        return keep
    points = relative[indices]
    ranges = np.linalg.norm(points, axis=1)
    radius = np.clip(radius_ratio * ranges, radius_min, radius_max)
    needed = np.full(len(points), int(step_neighbors[-1]))
    for limit, count in reversed(list(zip(step_ranges, step_neighbors))):
        needed[ranges < limit] = int(count)
    neighbours = cKDTree(points).query_ball_point(points, radius, return_length=True) - 1
    keep[indices] = neighbours >= needed
    return keep


class GlobalObstacleConfirmation(Node):
    """Require repeated observations before a cloud can invalidate a route."""

    def __init__(self):
        super().__init__('rtabmap_global_obstacle_confirmation')
        self.declare_parameter('input_topic', '/rtabmap/livox_safety')
        self.declare_parameter('output_topic', '/rtabmap/navigation_obstacle_cloud')
        # Kept as an explicit opt-in compatibility output. Navigation uses one
        # confirmed snapshot and one canonical topic by default.
        self.declare_parameter('local_output_topic', '/rtabmap/livox_local_confirmed')
        self.declare_parameter('publish_legacy_local_output', False)
        self.declare_parameter('target_frame', 'odom')
        self.declare_parameter('height_frame', 'base_link')
        self.declare_parameter('transform_timeout', 0.15)
        self.declare_parameter('use_latest_transform', False)
        self.declare_parameter('min_height', -0.10)
        self.declare_parameter('max_height', 2.50)
        self.declare_parameter('min_range', 0.05)  # m from range_origin (the LiDAR)
        self.declare_parameter('max_range', 10.0)
        self.declare_parameter('voxel_size', 0.10)
        # Every return needs neighbours within a radius graded with its range from
        # range_origin (see graded_support_mask), at every range.
        self.declare_parameter('support_radius_min', 0.03)
        self.declare_parameter('support_radius_ratio', 0.05)
        self.declare_parameter('support_radius_max', 0.40)
        self.declare_parameter('support_step_ranges', [0.5, 4.0, 6.0])
        self.declare_parameter('support_step_neighbors', [4, 3, 2, 1])
        # Livox CustomMsg carries a point status tag. The native preprocessor
        # applies the same conservative rule to its shared mapping/safety
        # snapshot; this second check also protects replayed input clouds.
        self.declare_parameter('use_tag_filter', True)
        # Closer than this to range_origin (the LiDAR) the near confirmation rule below
        # applies instead of the general one.
        self.declare_parameter('near_support_range', 0.0)
        # Within near_support_range: frames a voxel must be seen in, and frames it may
        # be missed in between, before it is confirmed (0 keeps the general values).
        # Tighten only admission. Confirmed dark objects may miss scans and keep
        # the general gap tolerance; requiring uninterrupted returns erased them.
        self.declare_parameter('near_confirmation_frames', 0)
        self.declare_parameter('near_maximum_gap_frames', -1)
        # Near-field mixed/multipath returns can form a radial streak: points
        # along one Livox bearing without support in adjacent bearings. Keep
        # the raw safety cloud unchanged and filter this only for navigation.
        self.declare_parameter('radial_filter_max_range', 2.0)
        # Same-beam ghosts in front of a close dark surface (see same_beam_ghost_mask),
        # measured from range_origin. 0 disables.
        self.declare_parameter('ghost_filter_max_range', 0.0)
        self.declare_parameter('ghost_filter_surface_range', 0.70)
        # Graded with range: near_* up to near_range, the plain values from far_range.
        self.declare_parameter('ghost_filter_near_range', 0.15)
        self.declare_parameter('ghost_filter_far_range', 0.25)
        self.declare_parameter('ghost_filter_near_cone_deg', 20.0)
        self.declare_parameter('ghost_filter_cone_deg', 8.0)
        self.declare_parameter('ghost_filter_near_min_gap', 0.02)
        self.declare_parameter('ghost_filter_min_gap', 0.05)
        self.declare_parameter('ghost_filter_min_support', 2)
        # The tag, static-map exclusion, radial support and multi-frame confirmation
        # checks apply only within this range of the sensor; farther returns pass them
        # unchanged. 0 checks all. The graded support check applies at every range.
        self.declare_parameter('filter_max_range', 0.0)
        self.declare_parameter('range_origin_x', 0.0)
        self.declare_parameter('range_origin_y', 0.0)
        self.declare_parameter('range_origin_z', 0.0)
        self.declare_parameter('radial_filter_angular_bin', 0.02)
        self.declare_parameter('radial_filter_range_tolerance', 0.12)
        self.declare_parameter('confirmation_match_radius', 0.15)
        self.declare_parameter('confirmation_frames', 2)
        # Both dynamic layers require two observations before accepting a
        # candidate, so a single-scan return is rejected consistently.
        self.declare_parameter('local_confirmation_frames', 2)
        # A safety cloud observes walls that are already encoded in /map.
        # Keep those static returns out of the dynamic costmap input, while a
        # small dilation absorbs normal map-to-odom registration error.
        self.declare_parameter('static_obstacle_exclusion_radius', 0.10)
        self.declare_parameter('maximum_gap_frames', 1)
        self.declare_parameter('history_frames', 12)
        self.declare_parameter('max_input_age', 0.45)
        self.declare_parameter('max_confirmation_gap', 0.50)
        self.declare_parameter('enable_stale_local_clearer', False)
        self.declare_parameter('stale_clear_confirmation_seconds', 0.50)
        self.declare_parameter('stale_clear_cooldown_seconds', 2.0)
        self.declare_parameter('stale_clear_min_cells', 12)
        self.declare_parameter('stale_clear_match_radius', 0.20)
        self.target_frame = self.get_parameter('target_frame').value
        self.use_latest_transform = bool(
            self.get_parameter('use_latest_transform').value)
        self.tf_timeout = Duration(seconds=float(
            self.get_parameter('transform_timeout').value))
        self.min_height = float(self.get_parameter('min_height').value)
        self.max_height = float(self.get_parameter('max_height').value)
        self.min_range = float(self.get_parameter('min_range').value)
        self.max_range = float(self.get_parameter('max_range').value)
        self.voxel_size = max(0.01, float(self.get_parameter('voxel_size').value))
        self.use_tag_filter = bool(self.get_parameter('use_tag_filter').value)
        self.support_radius_min = max(0.0, float(self.get_parameter('support_radius_min').value))
        self.support_radius_ratio = max(0.0, float(
            self.get_parameter('support_radius_ratio').value))
        self.support_radius_max = max(self.support_radius_min, float(
            self.get_parameter('support_radius_max').value))
        self.support_step_ranges = [
            float(value) for value in self.get_parameter('support_step_ranges').value]
        self.support_step_neighbors = [
            int(value) for value in self.get_parameter('support_step_neighbors').value]
        if len(self.support_step_neighbors) != len(self.support_step_ranges) + 1:
            raise ValueError('support_step_neighbors needs one more entry than support_step_ranges')
        self.near_support_range = max(0.0, float(
            self.get_parameter('near_support_range').value))
        self.near_confirmation_frames = int(self.get_parameter('near_confirmation_frames').value)
        self.near_maximum_gap_frames = int(self.get_parameter('near_maximum_gap_frames').value)
        self.radial_filter_max_range = max(0.0, float(
            self.get_parameter('radial_filter_max_range').value))
        self.ghost_filter_max_range = max(0.0, float(
            self.get_parameter('ghost_filter_max_range').value))
        self.ghost_filter_surface_range = max(0.0, float(
            self.get_parameter('ghost_filter_surface_range').value))
        self.ghost_filter_near_range = max(0.0, float(
            self.get_parameter('ghost_filter_near_range').value))
        self.ghost_filter_far_range = max(self.ghost_filter_near_range, float(
            self.get_parameter('ghost_filter_far_range').value))
        self.ghost_filter_near_cone = np.radians(max(0.1, float(
            self.get_parameter('ghost_filter_near_cone_deg').value)))
        self.ghost_filter_cone = np.radians(max(0.1, float(
            self.get_parameter('ghost_filter_cone_deg').value)))
        self.ghost_filter_near_min_gap = max(0.0, float(
            self.get_parameter('ghost_filter_near_min_gap').value))
        self.ghost_filter_min_gap = max(0.0, float(
            self.get_parameter('ghost_filter_min_gap').value))
        self.ghost_filter_min_support = max(1, int(
            self.get_parameter('ghost_filter_min_support').value))
        self.radial_filter_angular_bin = max(1e-3, float(
            self.get_parameter('radial_filter_angular_bin').value))
        self.radial_filter_range_tolerance = max(0.0, float(
            self.get_parameter('radial_filter_range_tolerance').value))
        self.filter_max_range = max(0.0, float(self.get_parameter('filter_max_range').value))
        self.range_origin = np.array([
            float(self.get_parameter('range_origin_%s' % axis).value) for axis in 'xyz'])
        self.confirmation_match_radius = max(0.0, float(
            self.get_parameter('confirmation_match_radius').value))
        self.confirmation_frames = max(1, int(
            self.get_parameter('confirmation_frames').value))
        self.local_confirmation_frames = max(1, int(
            self.get_parameter('local_confirmation_frames').value))
        self.static_obstacle_exclusion_radius = max(0.0, float(
            self.get_parameter('static_obstacle_exclusion_radius').value))
        self.maximum_gap_frames = max(0, int(
            self.get_parameter('maximum_gap_frames').value))
        self.history_frames = max(self.confirmation_frames, int(
            self.get_parameter('history_frames').value))
        self.max_input_age_ns = int(max(0.01, float(
            self.get_parameter('max_input_age').value)) * 1e9)
        self.max_confirmation_gap_ns = int(max(0.01, float(
            self.get_parameter('max_confirmation_gap').value)) * 1e9)
        self.last_input_stamp_ns = None

        self.last_cloud_callback_monotonic = None
        self.cloud_callback_intervals = deque(maxlen=8)
        self.current_callback_started = None
        self.enable_stale_local_clearer = bool(
            self.get_parameter('enable_stale_local_clearer').value)
        self.stale_clear_confirmation_seconds = max(0.0, float(
            self.get_parameter('stale_clear_confirmation_seconds').value))
        self.stale_clear_cooldown_seconds = max(0.0, float(
            self.get_parameter('stale_clear_cooldown_seconds').value))
        self.stale_clear_min_cells = max(1, int(
            self.get_parameter('stale_clear_min_cells').value))
        self.stale_clear_match_radius = max(0.0, float(
            self.get_parameter('stale_clear_match_radius').value))
        self.frame_index = 0
        self.history = {}
        self.near_history = {}
        self.publish_legacy_local_output = bool(
            self.get_parameter('publish_legacy_local_output').value)
        self.last_diagnostic_at = 0.0
        self.latest_confirmed_cells = set()
        self.latest_confirmed_at = None
        self.static_map = None
        self.static_obstacle_mask = None
        self.navigation_active = False
        self.stale_blockage_since = None
        self.last_stale_clear_at = None
        self.tf_buffer = Buffer()
        # Transforms are received on their own node and thread. on_cloud waits
        # for the transform at the cloud stamp; with the listener on this node's
        # single executor thread nothing could arrive during that wait, every
        # cloud was dropped and the node fell further behind (up to 182 s of
        # transform_error in navigation_session_20261110_184318).
        self.tf_node = rclpy.create_node(
            self.get_name() + '_tf', use_global_arguments=False)
        self.tf_listener = TransformListener(self.tf_buffer, self.tf_node)
        self.tf_executor = SingleThreadedExecutor()
        self.tf_executor.add_node(self.tf_node)
        self.tf_thread = threading.Thread(target=self._spin_tf, daemon=True)
        self.tf_thread.start()
        cloud_qos = QoSProfile(
            depth=2, reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE)
        self.publisher = self.create_publisher(
            PointCloud2, self.get_parameter('output_topic').value, cloud_qos)
        self.local_publisher = None
        if self.publish_legacy_local_output:
            self.local_publisher = self.create_publisher(
                PointCloud2, self.get_parameter('local_output_topic').value,
                cloud_qos)
        self.diagnostic_publisher = self.create_publisher(
            String, '/rtabmap/global_obstacle_confirmation_state', 2)
        self.hygiene_publisher = self.create_publisher(
            String, '/rtabmap/local_costmap_hygiene_state', 2)
        self.create_subscription(
            PointCloud2, self.get_parameter('input_topic').value, self.on_cloud,
            cloud_qos)
        # This subscription is part of the normal dynamic-obstacle pipeline,
        # not only the optional stale-mark cleanup path below.
        map_qos = QoSProfile(
            depth=2, reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(OccupancyGrid, '/map', self.on_static_map, map_qos)
        if self.enable_stale_local_clearer:
            self.create_subscription(
                Costmap, '/local_costmap/costmap_raw', self.on_local_costmap, 2)
            self.create_subscription(
                GoalStatusArray, '/navigate_to_pose/_action/status',
                self.on_navigation_status, map_qos)
            self.local_clear_client = self.create_client(
                ClearEntireCostmap, '/local_costmap/clear_entirely_local_costmap')
        else:
            self.local_clear_client = None

    def _spin_tf(self):
        try:
            self.tf_executor.spin()
        except ExternalShutdownException:
            pass

    def destroy_node(self):
        self.tf_executor.shutdown()
        self.tf_thread.join(timeout=1.0)
        self.tf_node.destroy_node()
        return super().destroy_node()

    @staticmethod
    def _livox_tag_valid_mask(tags):
        """Keep only Livox points with normal/medium confidence in all fields.

        Mid-360 tags encode three two-bit confidence fields: spatial glue
        returns (bits 0-1), rain/fog/dust returns (bits 2-3), and other return
        properties (bits 4-5). Bits 6-7 are reserved. The previous check
        ignored bits 2-3 and the reserved bits, allowing low-confidence
        particle returns and reserved-tag packets into the dynamic map.
        Medium confidence is retained because a dark matte object can produce
        a weak but valid return; only low/reserved confidence is rejected.
        """
        tags = np.asarray(tags, dtype=np.uint8)
        spatial_confidence = tags & 0x03
        particle_confidence = (tags >> 2) & 0x03
        other_confidence = (tags >> 4) & 0x03
        reserved = tags >> 6
        return ((spatial_confidence <= 1) &
                (particle_confidence <= 1) &
                (other_confidence <= 1) &
                (reserved == 0))

    def on_cloud(self, message):
        callback_started = time.monotonic()
        if self.last_cloud_callback_monotonic is not None:
            self.cloud_callback_intervals.append(
                callback_started - self.last_cloud_callback_monotonic)
        self.last_cloud_callback_monotonic = callback_started
        self.current_callback_started = callback_started
        stamp_ns = Time.from_msg(message.header.stamp).nanoseconds
        now_ns = self.get_clock().now().nanoseconds
        if not self.cloud_stamp_is_current(
                stamp_ns, now_ns, self.last_input_stamp_ns, self.max_input_age_ns):
            self._report_counts(0, 0, 0, 'stale_or_out_of_order_cloud')
            return
        try:
            # Keep cloud and TF at acquisition time. Latest-TF mode remains
            # an explicit compatibility option, never the navigation default.
            transform_time = (
                Time() if self.use_latest_transform
                else Time.from_msg(message.header.stamp))
            transform = self.tf_buffer.lookup_transform(
                self.target_frame, message.header.frame_id,
                transform_time, timeout=self.tf_timeout)
            points = point_cloud2.read_points(message, skip_nans=False)
            if not {'x', 'y', 'z'}.issubset(points.dtype.names or ()):
                raise ValueError('cloud must contain x, y and z fields')
            source_xyz = np.column_stack((points['x'], points['y'], points['z'])).astype(
                np.float64)
            valid = np.isfinite(source_xyz).all(axis=1)
            # From the LiDAR (range_origin), not the input frame's origin: base_link sits
            # 0.30 m behind the LiDAR, so a 0.35 m limit from it hid nothing real yet
            # meant something different on every side of the sensor.
            ranges = np.linalg.norm(source_xyz - self.range_origin, axis=1)
            valid &= ranges >= self.min_range
            valid &= ranges <= self.max_range
            height_transform = self.tf_buffer.lookup_transform(
                str(self.get_parameter('height_frame').value), message.header.frame_id,
                Time.from_msg(message.header.stamp), timeout=self.tf_timeout)
            valid &= self._height_valid_mask(source_xyz, height_transform)
            # Returns beyond filter_max_range are kept as received.
            far = self._beyond_filter_range(source_xyz)
            tag_rejected = 0
            if self.use_tag_filter and 'tag' in (points.dtype.names or ()):
                tags = points['tag'].astype(np.uint8, copy=False)
                # This node filters the candidate snapshot; the preprocessor
                # has already applied the rule before Collision Monitor sees
                # its safety topic.
                tag_valid = self._livox_tag_valid_mask(tags) | far
                tag_rejected = int(np.count_nonzero(valid & ~tag_valid))
                valid &= tag_valid
            ghost = same_beam_ghost_mask(
                source_xyz - self.range_origin, valid, self.ghost_filter_max_range,
                self.ghost_filter_surface_range, self.ghost_filter_near_range,
                self.ghost_filter_far_range, self.ghost_filter_near_cone, self.ghost_filter_cone,
                self.ghost_filter_near_min_gap, self.ghost_filter_min_gap,
                self.ghost_filter_min_support)
            ghost_rejected = int(np.count_nonzero(ghost))
            valid &= ~ghost
            target_xyz = self._transform_points(source_xyz, transform)
            static_rejected = self._static_obstacle_matches(target_xyz, transform_time) & ~far
            valid &= ~static_rejected
            before_spatial_filter = valid.copy()
            near_support = (np.linalg.norm(source_xyz - self.range_origin, axis=1) <=
                            self.near_support_range)
            supported = graded_support_mask(
                source_xyz - self.range_origin, valid, self.support_radius_min,
                self.support_radius_ratio, self.support_radius_max,
                self.support_step_ranges, self.support_step_neighbors)
            valid &= supported
            spatial_rejected = int(np.count_nonzero(before_spatial_filter & ~valid))
            # Bearing/range consistency must be evaluated from the sensor
            # origin. target_xyz is in odom and its origin moves with the
            # robot, so using it here would make a radial streak test depend
            # on the robot's global position rather than the Livox rays.
            radial_supported = self._radial_support_mask(
                source_xyz - self.range_origin, valid) | far
            radial_rejected = int(np.count_nonzero(valid & ~radial_supported))
            valid &= radial_supported
            if (self.last_input_stamp_ns is not None and
                    stamp_ns - self.last_input_stamp_ns > self.max_confirmation_gap_ns):
                self.history.clear()
                self.near_history.clear()
            self.last_input_stamp_ns = stamp_ns
            self.frame_index += 1
            near_rule = self.near_confirmation_frames > 0 or self.near_maximum_gap_frames >= 0
            confirmed_voxels = self._update_history(
                target_xyz, valid & ~near_support if near_rule else valid,
                self.history, self.confirmation_frames)
            if near_rule:
                confirmed_voxels |= self._update_history(
                    target_xyz, valid & near_support, self.near_history,
                    self.near_confirmation_frames or self.confirmation_frames,
                    self.near_maximum_gap_frames if self.near_maximum_gap_frames >= 0
                    else self.maximum_gap_frames,
                    confirmed_gap=self.maximum_gap_frames)
            voxels = np.floor(target_xyz / self.voxel_size).astype(np.int64)
            keep = valid & (far | np.fromiter(
                (tuple(voxel) in confirmed_voxels for voxel in voxels),
                dtype=bool, count=len(voxels)))
            self.latest_confirmed_cells = {
                (int(voxel[0]), int(voxel[1])) for voxel in voxels[keep]
            }
            self.latest_confirmed_at = time.monotonic()
            retained = points[keep].copy()
            retained['x'] = target_xyz[keep, 0].astype(retained['x'].dtype, copy=False)
            retained['y'] = target_xyz[keep, 1].astype(retained['y'].dtype, copy=False)
            retained['z'] = target_xyz[keep, 2].astype(retained['z'].dtype, copy=False)
            header = copy(message.header)
            header.frame_id = self.target_frame
            output = point_cloud2.create_cloud(header, message.fields, retained)
            output.is_dense = True
            self.publisher.publish(output)
            if self.local_publisher is not None:
                # Compatibility only: the legacy topic receives the exact
                # same confirmed target-frame snapshot, never a second
                # independently filtered history.
                self.local_publisher.publish(output)
            near = ranges <= 1.0
            self._report_counts(
                len(points), int(np.count_nonzero(valid)), len(retained),
                near_valid=int(np.count_nonzero(valid & near)),
                near_confirmed=int(np.count_nonzero(keep & near)),
                static_rejected=int(np.count_nonzero(static_rejected)),
                spatial_rejected=spatial_rejected,
                tag_rejected=tag_rejected,
                radial_rejected=radial_rejected,
                ghost_rejected=ghost_rejected)
        except TransformException as error:
            self._report_counts(0, 0, 0, 'transform_error')
            self.get_logger().warn(
                'Dropping global obstacle cloud: no %s <- %s transform: %s' %
                (self.target_frame, message.header.frame_id, error),
                throttle_duration_sec=2.0)
        except (KeyError, ValueError, TypeError) as error:
            self._report_counts(0, 0, 0, 'malformed_cloud')
            self.get_logger().error('Dropping malformed global obstacle cloud: %s' % error)

    @staticmethod
    def cloud_stamp_is_current(stamp_ns, now_ns, last_stamp_ns, max_age_ns):
        age_ns = now_ns - stamp_ns
        return (stamp_ns > 0 and -100_000_000 <= age_ns <= max_age_ns and
                (last_stamp_ns is None or stamp_ns > last_stamp_ns))

    def on_static_map(self, message):
        self.static_map = message
        occupancy = np.asarray(message.data, dtype=np.int16).reshape(
            message.info.height, message.info.width)
        occupied = occupancy >= 50
        radius_cells = int(np.ceil(
            self.static_obstacle_exclusion_radius / max(message.info.resolution, 1e-6)))
        if radius_cells <= 0:
            self.static_obstacle_mask = occupied
            return
        # This runs only when the latched static map changes. A circular
        # dilation makes small localization error at a wall stay static rather
        # than appearing as a moving obstacle alongside that wall.
        expanded = np.zeros_like(occupied)
        height, width = occupied.shape
        for offset_y in range(-radius_cells, radius_cells + 1):
            for offset_x in range(-radius_cells, radius_cells + 1):
                if offset_x * offset_x + offset_y * offset_y > radius_cells * radius_cells:
                    continue
                source_y0, source_y1 = max(0, -offset_y), min(height, height - offset_y)
                source_x0, source_x1 = max(0, -offset_x), min(width, width - offset_x)
                target_y0, target_y1 = max(0, offset_y), min(height, height + offset_y)
                target_x0, target_x1 = max(0, offset_x), min(width, width + offset_x)
                expanded[target_y0:target_y1, target_x0:target_x1] |= (
                    occupied[source_y0:source_y1, source_x0:source_x1])
        self.static_obstacle_mask = expanded

    def _static_obstacle_matches(self, target_xyz, transform_time):
        """Return points coincident with the dilated saved static map."""
        if self.static_map is None or self.static_obstacle_mask is None:
            return np.zeros(len(target_xyz), dtype=bool)
        try:
            if self.target_frame == 'map':
                map_xyz = target_xyz
            else:
                map_transform = self.tf_buffer.lookup_transform(
                    'map', self.target_frame, transform_time, timeout=self.tf_timeout)
                map_xyz = self._transform_points(target_xyz, map_transform)
        except TransformException:
            # Start-up localization may not have published map->odom yet.
            # Passing the point through is safer than suppressing a real
            # obstacle until that transform becomes available.
            return np.zeros(len(target_xyz), dtype=bool)
        info = self.static_map.info
        yaw = self._yaw(info.origin.orientation)
        cosine, sine = np.cos(yaw), np.sin(yaw)
        dx = map_xyz[:, 0] - info.origin.position.x
        dy = map_xyz[:, 1] - info.origin.position.y
        grid_x = np.floor((cosine * dx + sine * dy) / info.resolution).astype(np.int64)
        grid_y = np.floor((-sine * dx + cosine * dy) / info.resolution).astype(np.int64)
        inside = ((grid_x >= 0) & (grid_y >= 0) &
                  (grid_x < info.width) & (grid_y < info.height))
        matched = np.zeros(len(map_xyz), dtype=bool)
        matched[inside] = self.static_obstacle_mask[grid_y[inside], grid_x[inside]]
        return matched

    def on_navigation_status(self, message):
        self.navigation_active = any(
            item.status == GoalStatus.STATUS_EXECUTING
            for item in message.status_list)
        if not self.navigation_active:
            self.stale_blockage_since = None

    @staticmethod
    def _yaw(quaternion):
        return np.arctan2(
            2.0 * (quaternion.w * quaternion.z + quaternion.x * quaternion.y),
            1.0 - 2.0 * (quaternion.y * quaternion.y + quaternion.z * quaternion.z))

    def _static_map_value(self, x, y):
        if self.static_map is None:
            return None
        info = self.static_map.info
        if info.resolution <= 0:
            return None
        angle = self._yaw(info.origin.orientation)
        cosine, sine = np.cos(angle), np.sin(angle)
        dx, dy = x - info.origin.position.x, y - info.origin.position.y
        gx = cosine * dx + sine * dy
        gy = -sine * dx + cosine * dy
        ix = int(np.floor(gx / info.resolution))
        iy = int(np.floor(gy / info.resolution))
        if ix < 0 or iy < 0 or ix >= info.width or iy >= info.height:
            return None
        return self.static_map.data[iy * info.width + ix]

    def _confirmed_near(self, x, y):
        radius = int(np.ceil(self.stale_clear_match_radius / self.voxel_size))
        key_x, key_y = int(np.floor(x / self.voxel_size)), int(np.floor(y / self.voxel_size))
        for dx in range(-radius, radius + 1):
            for dy in range(-radius, radius + 1):
                if (key_x + dx, key_y + dy) in self.latest_confirmed_cells:
                    return True
        return False

    def on_local_costmap(self, message):
        if (not self.navigation_active or self.static_map is None or
                self.latest_confirmed_at is None or
                time.monotonic() - self.latest_confirmed_at > 0.5 or
                message.header.frame_id != 'odom'):
            self.stale_blockage_since = None
            return
        try:
            odom_base = self.tf_buffer.lookup_transform('odom', 'base_link', Time())
            map_odom = self.tf_buffer.lookup_transform('map', 'odom', Time())
        except TransformException:
            return
        robot_x, robot_y = (odom_base.transform.translation.x,
                            odom_base.transform.translation.y)
        robot_yaw = self._yaw(odom_base.transform.rotation)
        map_yaw = self._yaw(map_odom.transform.rotation)
        cosine, sine = np.cos(robot_yaw), np.sin(robot_yaw)
        map_cosine, map_sine = np.cos(map_yaw), np.sin(map_yaw)
        info = message.metadata
        stale_cells = 0
        for iy in range(info.size_y):
            for ix in range(info.size_x):
                if message.data[iy * info.size_x + ix] != 254:
                    continue
                x = info.origin.position.x + (ix + 0.5) * info.resolution
                y = info.origin.position.y + (iy + 0.5) * info.resolution
                body_x = cosine * (x - robot_x) + sine * (y - robot_y)
                body_y = -sine * (x - robot_x) + cosine * (y - robot_y)
                if not (0.37 <= body_x <= 1.50 and abs(body_y) <= 0.60):
                    continue
                map_x = map_odom.transform.translation.x + map_cosine * x - map_sine * y
                map_y = map_odom.transform.translation.y + map_sine * x + map_cosine * y
                static_value = self._static_map_value(map_x, map_y)
                # Unknown or out-of-bounds map cells are static-map evidence
                # too. Only a known-free static cell can prove this is a
                # stale dynamic mark.
                if static_value is None or static_value < 0 or static_value >= 50:
                    continue
                if not self._confirmed_near(x, y):
                    stale_cells += 1
        now = time.monotonic()
        if stale_cells < self.stale_clear_min_cells:
            self.stale_blockage_since = None
            return
        if self.stale_blockage_since is None:
            self.stale_blockage_since = now
            self.hygiene_publisher.publish(String(
                data=f'candidate:cells={stale_cells}'))
            return
        if now - self.stale_blockage_since < self.stale_clear_confirmation_seconds:
            return
        if (self.last_stale_clear_at is not None and
                now - self.last_stale_clear_at < self.stale_clear_cooldown_seconds):
            return
        if self.local_clear_client is None or not self.local_clear_client.service_is_ready():
            self.hygiene_publisher.publish(String(data='clear_service_unavailable'))
            return
        self.local_clear_client.call_async(ClearEntireCostmap.Request())
        self.last_stale_clear_at = now
        self.stale_blockage_since = None
        self.hygiene_publisher.publish(String(data=f'cleared_stale_cells={stale_cells}'))

    def _report_counts(self, input_count, valid_count, confirmed_count, state='ok',
                       near_valid=0, near_confirmed=0, static_rejected=0,
                       spatial_rejected=0, tag_rejected=0,
                       radial_rejected=0, ghost_rejected=0):
        # The session logger records this tiny 1 Hz status rather than copying
        # full Livox clouds into its own Python process. A persistent local
        # blockage with no confirmed points can then be diagnosed in one log.
        now = time.monotonic()
        if now - self.last_diagnostic_at >= 1.0:
            self.last_diagnostic_at = now
            mean_interval = (
                sum(self.cloud_callback_intervals) / len(self.cloud_callback_intervals)
                if self.cloud_callback_intervals else 0.0)
            input_rate_hz = 1.0 / mean_interval if mean_interval > 0.0 else 0.0
            callback_ms = (
                max(0.0, now - self.current_callback_started) * 1000.0
                if self.current_callback_started is not None else 0.0)
            self.diagnostic_publisher.publish(String(
                data=f'{state}:input={input_count},valid={valid_count},'
                     f'confirmed={confirmed_count},near_valid={near_valid},'
                     f'near_confirmed={near_confirmed},'
                     f'static_rejected={static_rejected},'
                     f'spatial_rejected={spatial_rejected},'
                     f'tag_rejected={tag_rejected},'
                     f'radial_rejected={radial_rejected},'
                     f'ghost_rejected={ghost_rejected},'
                     f'frame={self.target_frame},processed_frames={self.frame_index},'
                     f'input_rate_hz={input_rate_hz:.2f},callback_ms={callback_ms:.1f}'))

    @staticmethod
    def _pack_voxel_keys(voxels):
        """Encode bounded signed voxel coordinates as sortable uint64 keys."""
        voxels = np.asarray(voxels, dtype=np.int64)
        if voxels.size == 0:
            return np.empty(0, dtype=np.uint64)
        if (np.any(voxels < -_VOXEL_KEY_BIAS) or
                np.any(voxels >= _VOXEL_KEY_MAX)):
            return None
        biased = (voxels + _VOXEL_KEY_BIAS).astype(np.uint64, copy=False)
        return (biased[:, 0] << 42) | (biased[:, 1] << 21) | biased[:, 2]

    def _beyond_filter_range(self, source_xyz):
        """Points farther than filter_max_range from the sensor (in the cloud frame)."""
        if self.filter_max_range <= 0.0 or len(source_xyz) == 0:
            return np.zeros(len(source_xyz), dtype=bool)
        return np.linalg.norm(source_xyz - self.range_origin, axis=1) > self.filter_max_range

    def _radial_support_mask(self, points, valid):
        """Reject near-field returns supported only along one bearing.

        A real object surface normally occupies adjacent horizontal bearings.
        A mixed or multipath Livox return can instead appear as a line of
        points between the sensor and a small target. Such a line passes a
        3-D voxel-neighbour check because its points are adjacent along the
        ray, so require at least one nearby bearing with a similar range.
        Points beyond the near-field limit are left unchanged.
        """
        keep = valid.copy()
        if not np.any(valid) or self.radial_filter_max_range <= 0.0:
            return keep
        xy_range = np.hypot(points[:, 0], points[:, 1])
        near = valid & (xy_range <= self.radial_filter_max_range)
        indices = np.flatnonzero(near)
        if len(indices) < 2:
            return keep
        angles = np.arctan2(points[:, 1], points[:, 0])
        bin_size = self.radial_filter_angular_bin
        bins = np.floor((angles[indices] + np.pi) / bin_size).astype(np.int64)

        # Sort each bearing bin by range. Search intervals in adjacent bins
        # instead of checking every point against Python lists.
        order = np.lexsort((xy_range[indices], bins))
        sorted_bins = bins[order]
        sorted_indices = indices[order]
        sorted_ranges = xy_range[sorted_indices]
        unique_bins, starts, counts = np.unique(
            sorted_bins, return_index=True, return_counts=True)
        by_bin = {
            int(angle_bin): (sorted_indices[start:start + count],
                             sorted_ranges[start:start + count])
            for angle_bin, start, count in zip(unique_bins, starts, counts)
        }
        supported = np.zeros(len(points), dtype=bool)
        base_tolerance = self.radial_filter_range_tolerance
        for angle_bin, (bin_indices, bin_ranges) in by_bin.items():
            for offset in (-2, -1, 1, 2):
                neighbor = by_bin.get(angle_bin + offset)
                if neighbor is None:
                    continue
                neighbor_ranges = neighbor[1]
                lower = bin_ranges - np.maximum(base_tolerance, 0.08 * bin_ranges)
                upper = np.maximum(
                    bin_ranges + base_tolerance,
                    bin_ranges / (1.0 - 0.08))
                first = np.searchsorted(neighbor_ranges, lower, side='left')
                past_last = np.searchsorted(neighbor_ranges, upper, side='right')
                supported[bin_indices] |= past_last > first
        keep[near] = supported[near]
        return keep

    def _update_history(self, points, valid, history, confirmation_frames, maximum_gap=None,
                        confirmed_gap=None):
        maximum_gap = self.maximum_gap_frames if maximum_gap is None else maximum_gap
        confirmed_gap = maximum_gap if confirmed_gap is None else confirmed_gap
        current_voxels = np.unique(
            np.floor(points[valid] / self.voxel_size).astype(np.int64), axis=0)
        if len(current_voxels) == 0:
            self._prune_history(history)
            return set()

        previous_voxels = (
            np.asarray(list(history.keys()), dtype=np.int64).reshape(-1, 3)
            if history else np.empty((0, 3), dtype=np.int64))
        previous_values = (
            np.asarray(list(history.values()), dtype=np.int64).reshape(-1, 2)
            if history else np.empty((0, 2), dtype=np.int64))
        previous_keys = self._pack_voxel_keys(previous_voxels)
        if (self._pack_voxel_keys(current_voxels) is None or
                previous_keys is None):
            return self._update_history_reference(
                current_voxels, history, confirmation_frames, maximum_gap, confirmed_gap)

        match_cells = int(np.ceil(self.confirmation_match_radius / self.voxel_size))
        match_radius_squared = (self.confirmation_match_radius / self.voxel_size) ** 2
        offsets = [
            (dx, dy, dz)
            for dx in range(-match_cells, match_cells + 1)
            for dy in range(-match_cells, match_cells + 1)
            for dz in range(-match_cells, match_cells + 1)
            if dx * dx + dy * dy + dz * dz <= match_radius_squared]

        previous_counts = np.zeros(len(current_voxels), dtype=np.int64)
        if len(previous_keys):
            order = np.argsort(previous_keys)
            previous_keys = previous_keys[order]
            previous_values = previous_values[order]
            for offset in offsets:
                neighbor_keys = self._pack_voxel_keys(current_voxels + offset)
                if neighbor_keys is None:
                    return self._update_history_reference(
                        current_voxels, history, confirmation_frames, maximum_gap, confirmed_gap)
                positions = np.searchsorted(previous_keys, neighbor_keys)
                found = positions < len(previous_keys)
                found_indices = np.flatnonzero(found)
                found[found_indices] = (
                    previous_keys[positions[found_indices]] == neighbor_keys[found_indices])
                if not np.any(found):
                    continue
                safe_positions = np.minimum(positions, len(previous_keys) - 1)
                allowed_gap = np.where(previous_values[safe_positions, 1] >= confirmation_frames,
                                       confirmed_gap, maximum_gap)
                found &= (self.frame_index - previous_values[safe_positions, 0] <= allowed_gap + 1)
                previous_counts = np.maximum(
                    previous_counts,
                    np.where(found, previous_values[safe_positions, 1], 0))

        counts = np.where(previous_counts > 0, previous_counts + 1, 1)
        history.update({
            tuple(map(int, voxel)): (self.frame_index, int(count))
            for voxel, count in zip(current_voxels, counts)})
        self._prune_history(history)
        return {
            tuple(map(int, voxel))
            for voxel, count in zip(current_voxels, counts)
            if count >= confirmation_frames}

    def _update_history_reference(self, current_voxels, history, confirmation_frames,
                                  maximum_gap=None, confirmed_gap=None):
        """Tuple-dictionary fallback for coordinates outside the packed-key range."""
        maximum_gap = self.maximum_gap_frames if maximum_gap is None else maximum_gap
        confirmed_gap = maximum_gap if confirmed_gap is None else confirmed_gap
        current = {tuple(map(int, voxel)) for voxel in current_voxels}
        confirmed = set()
        previous_history = history.copy()
        match_cells = int(np.ceil(self.confirmation_match_radius / self.voxel_size))
        match_radius_squared = (self.confirmation_match_radius / self.voxel_size) ** 2
        for voxel in current:
            previous_count = 0
            for dx in range(-match_cells, match_cells + 1):
                for dy in range(-match_cells, match_cells + 1):
                    for dz in range(-match_cells, match_cells + 1):
                        if dx * dx + dy * dy + dz * dz > match_radius_squared:
                            continue
                        previous_frame, candidate_count = previous_history.get(
                            (voxel[0] + dx, voxel[1] + dy, voxel[2] + dz),
                            (-self.history_frames, 0))
                        allowed_gap = (confirmed_gap if candidate_count >= confirmation_frames
                                       else maximum_gap)
                        if self.frame_index - previous_frame <= allowed_gap + 1:
                            previous_count = max(previous_count, candidate_count)
            count = previous_count + 1 if previous_count else 1
            history[voxel] = (self.frame_index, count)
            if count >= confirmation_frames:
                confirmed.add(voxel)
        self._prune_history(history)
        return confirmed

    def _prune_history(self, history):
        expiry = self.frame_index - self.history_frames
        for voxel, item in list(history.items()):
            if item[0] < expiry:
                del history[voxel]

    def _height_valid_mask(self, points, transform):
        """Height is relative to the robot, independent of map/odom elevation."""
        robot_xyz = self._transform_points(points, transform)
        return (np.isfinite(robot_xyz).all(axis=1) &
                (robot_xyz[:, 2] >= self.min_height) &
                (robot_xyz[:, 2] <= self.max_height))

    @staticmethod
    def _transform_points(points, transform):
        translation = transform.transform.translation
        rotation = transform.transform.rotation
        q = np.array((rotation.x, rotation.y, rotation.z), dtype=np.float64)
        uv = np.cross(q, points)
        rotated = points + 2.0 * (rotation.w * uv + np.cross(q, uv))
        return rotated + np.array((translation.x, translation.y, translation.z), dtype=np.float64)


def main():
    rclpy.init()
    node = GlobalObstacleConfirmation()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
