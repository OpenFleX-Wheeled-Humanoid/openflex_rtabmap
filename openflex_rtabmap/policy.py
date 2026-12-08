"""Small deterministic policies used by ROS nodes and tested without ROS."""

import ast
import math
import os
import re
import statistics
from collections import deque
from pathlib import Path

import numpy as np
import yaml
from openflex_rtabmap.nav_core.geometry import polygon_samples, rectangle_samples, motion_step


class CostmapGridView:
    """Keep one NumPy view of an incoming ROS costmap for repeated checks."""

    def __init__(self, message):
        self.header = message.header
        self.metadata = message.metadata
        self.data = np.asarray(message.data, dtype=np.uint8)


class RecentEstimateMedian:
    """Median of the recent accepted map-to-odom estimates.

    map->odom changes only as odometry drifts, but in a large open space
    successive RTAB-Map matches land on different map nodes and jump by
    20-50 cm. The median of the last few keeps a real relocation (it wins
    once most of the window agrees) and drops the single-match jumps.
    """

    def __init__(self, window=1, horizon=8.0):
        self.window = max(1, int(window))
        self.horizon = max(0.0, float(horizon))
        self.clear()

    def clear(self):
        self.estimates = deque()

    def add(self, now, values):
        """Record (x, y, yaw) at time ``now`` and return the current median."""
        self.estimates.append((float(now), tuple(float(v) for v in values)))
        while len(self.estimates) > self.window or (
                self.estimates and now - self.estimates[0][0] > self.horizon):
            self.estimates.popleft()
        if len(self.estimates) == 1:
            return self.estimates[0][1]
        points = [v for _, v in self.estimates]
        yaw = math.atan2(statistics.median(math.sin(v[2]) for v in points),
                         statistics.median(math.cos(v[2]) for v in points))
        return (statistics.median(v[0] for v in points),
                statistics.median(v[1] for v in points), yaw)


def _se2_median(values):
    yaw = math.atan2(statistics.median(math.sin(v[2]) for v in values),
                     statistics.median(math.cos(v[2]) for v in values))
    return (statistics.median(v[0] for v in values),
            statistics.median(v[1] for v in values), yaw)


def _se2_deviation(first, second):
    return (math.hypot(first[0] - second[0], first[1] - second[1]),
            abs(normalize_angle(first[2] - second[2])))


class OdometryConsistencyGate:
    """Let odometry vet RTAB-Map's map->odom estimates.

    Among obstacles RTAB-Map accepts matches that jump 0.3-1.5 m between frames
    (navigation_session_20261112_165832: ten large-correction stops in 50 s, the
    applied pose up to 1.7 m wrong, back where it started once out of the clutter).
    Since the last trusted estimate the fused wheel/IMU odometry knows how far the
    robot moved; map->odom may only have drifted by an allowance that grows with
    that motion. An estimate inside the allowance is used as before. One outside
    it is held: map->odom stays put and the robot runs on odometry. A held run is
    accepted as a relocalization only when relocalize_count estimates agree within
    the agreement tolerance and were collected over relocalize_min_travel or
    relocalize_min_rotation of motion: the wrong matches above were consistent too,
    but only from a standing robot. After a held run, recovery_count in-allowance
    estimates must agree before one is applied, so a match still converging is not
    taken halfway.
    """

    def __init__(self, base_linear=0.20, base_yaw=math.radians(4.0),
                 linear_per_meter=0.05, yaw_per_meter=math.radians(1.0),
                 linear_per_radian=0.02, yaw_per_radian=0.03,
                 relocalize_count=5, relocalize_window=30.0,
                 agreement_linear=0.08, agreement_yaw=math.radians(2.0),
                 relocalize_min_travel=0.30, relocalize_min_rotation=math.radians(15.0),
                 recovery_count=3):
        self.base_linear = float(base_linear)
        self.base_yaw = float(base_yaw)
        self.linear_per_meter = float(linear_per_meter)
        self.yaw_per_meter = float(yaw_per_meter)
        self.linear_per_radian = float(linear_per_radian)
        self.yaw_per_radian = float(yaw_per_radian)
        self.relocalize_count = max(2, int(relocalize_count))
        self.relocalize_window = float(relocalize_window)
        self.agreement_linear = float(agreement_linear)
        self.agreement_yaw = float(agreement_yaw)
        self.relocalize_min_travel = float(relocalize_min_travel)
        self.relocalize_min_rotation = float(relocalize_min_rotation)
        self.recovery_count = max(1, int(recovery_count))
        self.reset()

    def reset(self):
        """Forget the trusted estimate, e.g. after an operator relocalization."""
        self.reference = None
        self.held = []
        self.recovery = []
        self.recovering = False

    def trust(self, path, rotation):
        """Record the odometry at which an estimate was last applied."""
        self.reference = (float(path), float(rotation))

    def allowance(self, path, rotation):
        if self.reference is None:
            return math.inf, math.inf
        travelled = max(0.0, path - self.reference[0])
        turned = max(0.0, rotation - self.reference[1])
        return (self.base_linear + self.linear_per_meter * travelled +
                self.linear_per_radian * turned,
                self.base_yaw + self.yaw_per_meter * travelled + self.yaw_per_radian * turned)

    def _agree(self, values, centre):
        return all(
            linear <= self.agreement_linear and yaw <= self.agreement_yaw
            for linear, yaw in (_se2_deviation(value, centre) for value in values))

    def observe(self, now, estimate, trusted, path, rotation):
        """Classify one accepted RTAB-Map estimate against the trusted map->odom.

        path and rotation are the odometry's accumulated travel (m, rad). Returns
        (decision, value): 'consistent' (use estimate), 'recovered' (use value, the
        median of agreeing estimates after a held run), 'relocalize' (use value as a
        large correction), or 'held' (do not use; value is the deviation in metres).
        """
        if self.reference is None or trusted is None:
            return 'consistent', estimate
        linear_limit, yaw_limit = self.allowance(path, rotation)
        linear, yaw = _se2_deviation(estimate, trusted)
        if linear > linear_limit or yaw > yaw_limit:
            self.recovering = True
            self.recovery = []
            self.held.append((float(now), estimate, float(path), float(rotation)))
            self.held = [item for item in self.held if now - item[0] <= self.relocalize_window]
            agreeing = [item for item in self.held if _se2_deviation(item[1], estimate)[0] <=
                        self.agreement_linear and _se2_deviation(item[1], estimate)[1] <=
                        self.agreement_yaw]
            if len(agreeing) >= self.relocalize_count:
                centre = _se2_median([item[1] for item in agreeing])
                moved = (agreeing[-1][2] - agreeing[0][2] >= self.relocalize_min_travel or
                         agreeing[-1][3] - agreeing[0][3] >= self.relocalize_min_rotation)
                if moved and self._agree([item[1] for item in agreeing], centre):
                    self.held = []
                    self.recovering = False
                    return 'relocalize', centre
            return 'held', linear
        self.held = []
        if not self.recovering:
            return 'consistent', estimate
        self.recovery = (self.recovery + [estimate])[-self.recovery_count:]
        if len(self.recovery) < self.recovery_count:
            return 'held', linear
        centre = _se2_median(self.recovery)
        if not self._agree(self.recovery, centre):
            return 'held', linear
        self.recovering = False
        self.recovery = []
        return 'recovered', centre


class CorrectionSettler:
    """Require a map-to-odom correction to remain settled before resuming."""

    def __init__(self, position_tolerance, yaw_tolerance,
                 linear_velocity_tolerance, angular_velocity_tolerance,
                 stable_duration):
        self.position_tolerance = max(0.0, float(position_tolerance))
        self.yaw_tolerance = max(0.0, float(yaw_tolerance))
        self.linear_velocity_tolerance = max(0.0, float(linear_velocity_tolerance))
        self.angular_velocity_tolerance = max(0.0, float(angular_velocity_tolerance))
        self.stable_duration = max(0.0, float(stable_duration))
        self.reset()

    def reset(self):
        self.stable_since = None

    def update(self, now, position_error, yaw_error, linear_velocity, angular_velocity):
        values = (now, position_error, yaw_error, linear_velocity, angular_velocity)
        if not all(math.isfinite(float(value)) for value in values):
            self.reset()
            return False
        stable = (
            abs(float(position_error)) <= self.position_tolerance and
            abs(float(yaw_error)) <= self.yaw_tolerance and
            abs(float(linear_velocity)) <= self.linear_velocity_tolerance and
            abs(float(angular_velocity)) <= self.angular_velocity_tolerance)
        if not stable:
            self.reset()
            return False
        now = float(now)
        if self.stable_since is None or now < self.stable_since:
            self.stable_since = now
        return now - self.stable_since >= self.stable_duration


class CorrectionLayerHandshake:
    """Match obstacle-layer acknowledgements to the active correction cycle."""

    def __init__(self):
        self.sequence = 0
        self.phase = 'idle'

    def begin(self):
        self.sequence += 1
        self.phase = 'waiting_for_pause'
        return self.sequence

    def observe(self, status):
        try:
            phase, sequence = str(status).rsplit(':', 1)
            sequence = int(sequence)
        except (ValueError, TypeError):
            return False
        if sequence != self.sequence:
            return False
        if phase == 'paused' and self.phase == 'waiting_for_pause':
            self.phase = 'paused'
            return True
        if phase == 'waiting_for_cloud' and self.phase in ('awaiting_cloud', 'waiting_for_cloud'):
            self.phase = 'waiting_for_cloud'
            return True
        if phase == 'ready' and self.phase in ('awaiting_cloud', 'waiting_for_cloud'):
            self.phase = 'ready'
            return True
        return False

    def resume_request(self):
        if self.phase == 'paused':
            self.phase = 'awaiting_cloud'
        if self.phase not in ('awaiting_cloud', 'waiting_for_cloud'):
            return None
        return 'resume:%d' % self.sequence

    @property
    def pending_request(self):
        if self.phase == 'waiting_for_pause':
            return 'start:%d' % self.sequence
        if self.phase in ('awaiting_cloud', 'waiting_for_cloud'):
            return 'resume:%d' % self.sequence
        return None

    @property
    def can_move_transform(self):
        return self.phase == 'paused'

    @property
    def can_finish(self):
        return self.phase == 'ready'

    def finish(self):
        self.phase = 'idle'


def parse_footprint(footprint):
    """Robot-frame collision outline from a Nav2 '[[x, y], ...]' string or point list.

    Returns None for an empty value, meaning the legacy padded rectangle.
    """
    if footprint is None or (isinstance(footprint, str) and not footprint.strip()):
        return None
    points = ast.literal_eval(footprint) if isinstance(footprint, str) else footprint
    outline = np.asarray(points, dtype=np.float64)
    if (outline.ndim != 2 or outline.shape[1] != 2 or len(outline) < 3 or
            not np.isfinite(outline).all()):
        raise ValueError('footprint must be at least three finite [x, y] points')
    return outline


def footprint_radius(length=0.74, width=0.66, padding=0.03, footprint=None):
    """Farthest point of the collision outline from the robot origin."""
    if footprint is None:
        return math.hypot(float(length) * 0.5 + float(padding),
                          float(width) * 0.5 + float(padding))
    outline = np.asarray(footprint, dtype=np.float64)
    return float(np.max(np.hypot(outline[:, 0], outline[:, 1])))


def _rectangle_samples(costmap, pose, length, width, padding, footprint=None):
    metadata = costmap.metadata
    width_cells, height_cells = int(metadata.size_x), int(metadata.size_y)
    if len(costmap.data) < width_cells * height_cells:
        return None
    if footprint is not None:
        # The outline already carries its collision margin; padding is not added again.
        return polygon_samples(
            width_cells, height_cells, float(metadata.resolution),
            float(metadata.origin.position.x), float(metadata.origin.position.y),
            pose, footprint)
    return rectangle_samples(
        width_cells, height_cells, float(metadata.resolution),
        float(metadata.origin.position.x), float(metadata.origin.position.y),
        pose, float(length) * 0.5 + float(padding), float(width) * 0.5 + float(padding))


def _footprint_grid_samples(costmap, pose, length, width, padding, footprint=None):
    samples = _rectangle_samples(costmap, pose, length, width, padding, footprint)
    if samples is None:
        return None
    indices, _ = samples
    width_cells = int(costmap.metadata.size_x)
    return (np.asarray(costmap.data, dtype=np.uint8)[indices],
            indices % width_cells, indices // width_cells)


def footprint_cost(costmap, pose, length=0.74, width=0.66, padding=0.03, footprint=None):
    """Return the worst cost under the chassis collision outline.

    ``footprint`` is the robot-frame outline (already padded); without it the
    legacy rectangle of ``length`` x ``width`` grown by ``padding`` is used.
    """
    samples = _footprint_grid_samples(
        costmap, pose, length, width, padding, footprint)
    return 255 if samples is None else int(np.max(samples[0]))


def footprint_lethal_cells(costmap, pose, length=0.74, width=0.66,
                          padding=0.03, collision_cost=254, footprint=None):
    """Return world-stable lethal cell IDs under the outline, or None if unknown."""
    penetrations = footprint_lethal_penetrations(
        costmap, pose, length, width, padding, collision_cost, footprint)
    return frozenset(penetrations) if penetrations is not None else None


def footprint_lethal_penetrations(costmap, pose, length=0.74, width=0.66,
                                  padding=0.03, collision_cost=254, footprint=None):
    """Map lethal cells to their outline/cell-square overlap depth in meters."""
    samples = _rectangle_samples(costmap, pose, length, width, padding, footprint)
    if samples is None:
        return None
    indices, depths = samples
    values = np.asarray(costmap.data, dtype=np.uint8)[indices]
    if np.any(values == 255):
        return None
    lethal = values >= collision_cost
    indices, depths = indices[lethal], depths[lethal]
    metadata = costmap.metadata
    resolution = float(metadata.resolution)
    centers_x = float(metadata.origin.position.x) + (indices % int(metadata.size_x) + 0.5) * resolution
    centers_y = float(metadata.origin.position.y) + (indices // int(metadata.size_x) + 0.5) * resolution
    return {(int(x), int(y)): float(d) for x, y, d in zip(
        np.rint(centers_x * 1_000_000).astype(np.int64),
        np.rint(centers_y * 1_000_000).astype(np.int64), depths)}


def footprint_lethal_count(costmap, pose, length=0.74, width=0.66,
                          padding=0.03, collision_cost=254, footprint=None):
    """Count unique lethal cells under the outline; unknown returns None."""
    cells = footprint_lethal_cells(
        costmap, pose, length, width, padding, collision_cost, footprint)
    return len(cells) if cells is not None else None


def _polygon_signed_distance(points, outline):
    """Distance from each point to the outline, positive inside."""
    a = outline
    edge = np.roll(outline, -1, axis=0) - a
    relative = points[:, None, :] - a[None, :, :]
    t = np.clip((relative * edge).sum(-1) / np.maximum((edge * edge).sum(-1), 1e-18), 0.0, 1.0)
    offset = relative - t[..., None] * edge[None]
    distance = np.sqrt((offset * offset).sum(-1)).min(axis=1)
    ay, by = a[None, :, 1], (a + edge)[None, :, 1]
    px, py = points[:, None, 0], points[:, None, 1]
    with np.errstate(divide='ignore', invalid='ignore'):
        crossing_x = a[None, :, 0] + (py - ay) * edge[None, :, 0] / (by - ay)
    crosses = ((ay > py) != (by > py)) & (px < crossing_x)
    inside = np.count_nonzero(crosses, axis=1) % 2 == 1
    return np.where(inside, distance, -distance)


def footprint_point_penetrations(pose, points, length=0.74, width=0.66,
                                 padding=0.03, point_padding=0.0, footprint=None):
    """Return live point-cloud indices and overlap depths inside the outline."""
    if points is None:
        return {}
    cloud = np.asarray(points, dtype=np.float64)
    if cloud.size == 0:
        return {}
    if cloud.ndim != 2 or cloud.shape[1] < 2:
        return None
    cloud = cloud[:, :2]
    valid = np.isfinite(cloud).all(axis=1)
    if not np.all(valid):
        cloud = cloud[valid]
        source_indices = np.flatnonzero(valid)
    else:
        source_indices = np.arange(len(cloud))

    x, y, yaw = (float(value) for value in pose)
    if footprint is not None:
        outline = np.asarray(footprint, dtype=np.float64)
        reach = footprint_radius(footprint=outline) + float(point_padding)
        dx, dy = cloud[:, 0] - x, cloud[:, 1] - y
        near = dx * dx + dy * dy <= reach * reach + 1e-12
        if not np.any(near):
            return {}
        cosine, sine = math.cos(yaw), math.sin(yaw)
        local = np.column_stack((cosine * dx[near] + sine * dy[near],
                                 -sine * dx[near] + cosine * dy[near]))
        depths = _polygon_signed_distance(local, outline) + float(point_padding)
        overlap = depths >= -1e-9
        return {int(index): float(depth) for index, depth in zip(
            source_indices[near][overlap], depths[overlap])}
    half_x = float(length) * 0.5 + float(padding) + float(point_padding)
    half_y = float(width) * 0.5 + float(padding) + float(point_padding)
    cosine, sine = math.cos(yaw), math.sin(yaw)
    dx, dy = cloud[:, 0] - x, cloud[:, 1] - y
    local_x = cosine * dx + sine * dy
    local_y = -sine * dx + cosine * dy
    depth_x = half_x - np.abs(local_x)
    depth_y = half_y - np.abs(local_y)
    overlap = (depth_x >= -1e-9) & (depth_y >= -1e-9)
    indices = source_indices[overlap]
    depths = np.minimum(depth_x[overlap], depth_y[overlap])
    return {int(index): float(depth) for index, depth in zip(indices, depths)}


def collision_monitor_suppressed(requested, filtered, minimum_speed=0.06,
                                 compression_ratio=0.65,
                                 minimum_angular_speed=0.10):
    """Identify a substantial translational or rotational command compression."""
    requested_speed = math.hypot(float(requested[0]), float(requested[1]))
    filtered_speed = math.hypot(float(filtered[0]), float(filtered[1]))
    requested_yaw = abs(float(requested[2]))
    filtered_yaw = abs(float(filtered[2]))
    return ((requested_speed >= float(minimum_speed) and
             filtered_speed < requested_speed * float(compression_ratio)) or
            (requested_yaw >= float(minimum_angular_speed) and
             filtered_yaw < requested_yaw * float(compression_ratio)))


def command_direction_compatible(intended, selected, minimum_linear_speed=0.02,
                                 minimum_angular_speed=0.05):
    """Require a smoothed command to begin following the current command owner."""
    intended_x, intended_y, intended_yaw = (float(value) for value in intended)
    selected_x, selected_y, selected_yaw = (float(value) for value in selected)
    intended_speed = math.hypot(intended_x, intended_y)
    selected_speed = math.hypot(selected_x, selected_y)
    linear_threshold = max(0.0, float(minimum_linear_speed))
    angular_threshold = max(0.0, float(minimum_angular_speed))
    if intended_speed >= linear_threshold:
        if selected_speed < linear_threshold:
            return False
        return intended_x * selected_x + intended_y * selected_y > 0.0
    if selected_speed >= linear_threshold:
        return False
    if abs(intended_yaw) >= angular_threshold:
        return (abs(selected_yaw) >= angular_threshold and
                intended_yaw * selected_yaw > 0.0)
    return abs(selected_yaw) < angular_threshold


# m an overlap may deepen and still count as not deepening. While standing still the
# measured yaw rate is noise (+-0.003 rad/s); projected over the response latency it
# turned the outline enough to deepen a contact cell by ~1e-5 m, so with a 1e-6 m
# tolerance a manual reverse away from a box in front was refused in most cycles
# (navigation_session_20261112_145036, 368.4 s). 2 mm is far below a real push.
OVERLAP_DEPTH_TOLERANCE = 0.002


def lethal_overlap_is_non_deepening(penetrations, baseline, maximum_count=None):
    """Permit only the same world cells with non-increasing overlap depth."""
    if penetrations is None or baseline is None:
        return False
    count_limit = (len(baseline) if maximum_count is None
                   else min(len(baseline), max(0, int(maximum_count))))
    return (len(penetrations) <= count_limit and
            all(cell in baseline and depth <= baseline[cell] + OVERLAP_DEPTH_TOLERANCE
                for cell, depth in penetrations.items()))


def command_is_safe(costmap, pose, command, horizon=0.25, step=0.05,
                    length=0.74, width=0.66, padding=0.03,
                    current_velocity=None, response_latency=0.10,
                    max_linear_acceleration=0.30,
                    max_angular_acceleration=0.50, collision_cost=254,
                    max_linear_deceleration=0.30, max_angular_deceleration=0.50,
                    allow_initial_collision=False,
                    initial_collision_clearance_distance=0.30,
                    initial_collision_count=None, initial_collision_cells=None,
                    initial_collision_penetrations=None,
                    recovery_origin=None, point_obstacles=None,
                    point_padding=0.0, diagnostics=None, footprint=None):
    """Check the swept footprint from measured motion through a safe stop.

    The requested twist is applied under acceleration limits for ``horizon``,
    then braked completely. When no measured twist is supplied, the
    requested twist is treated as the current velocity for compatibility.
    """
    values = tuple(float(value) for value in command)
    if diagnostics is not None:
        diagnostics.clear()

    def record_failure(reason):
        if diagnostics is not None:
            diagnostics['reason'] = reason
        return False

    if len(values) != 3 or not all(math.isfinite(value) for value in values):
        return record_failure('invalid_command')
    target_x, target_y, target_yaw = values
    if current_velocity is None:
        velocity_x, velocity_y, velocity_yaw = values
    else:
        velocity = tuple(float(value) for value in current_velocity)
        if len(velocity) != 3 or not all(math.isfinite(value) for value in velocity):
            return record_failure('invalid_velocity')
        velocity_x, velocity_y, velocity_yaw = velocity

    resolution = max(0.01, float(step))
    linear_acceleration = max(0.01, float(max_linear_acceleration))
    angular_acceleration = max(0.01, float(max_angular_acceleration))
    acceleration = (linear_acceleration, linear_acceleration, angular_acceleration)
    braking = (max(0.01, float(max_linear_deceleration)),) * 2 + (
        max(0.01, float(max_angular_deceleration)),)
    x, y, yaw = (float(value) for value in pose)

    def safe_pose():
        return footprint_cost(
            costmap, (x, y, yaw), length, width, padding, footprint) < collision_cost

    def record_cells(penetrations):
        if diagnostics is not None:
            diagnostics['predicted_pose'] = [x, y, yaw]
            diagnostics['blocking_cells'] = [
                {'world_x': cell[0] / 1_000_000, 'world_y': cell[1] / 1_000_000,
                 'depth': depth} for cell, depth in sorted(penetrations.items())[:8]]
            stamp = getattr(costmap.header, 'stamp', None)
            diagnostics['costmap_stamp_ns'] = (
                int(stamp.sec) * 1_000_000_000 + int(stamp.nanosec)
                if stamp is not None else None)

    start_penetrations = footprint_lethal_penetrations(
        costmap, (x, y, yaw), length, width, padding, collision_cost, footprint)
    if start_penetrations is None:
        if not safe_pose() or allow_initial_collision:
            return record_failure('unknown_start')
        start_penetrations = {}
    start_cells = frozenset(start_penetrations)
    start_count = len(start_cells)
    initial_collision = start_count > 0
    if initial_collision and not allow_initial_collision:
        record_cells(start_penetrations)
        return record_failure('lethal_start')
    baseline_count = (start_count if initial_collision_count is None
                      else int(initial_collision_count))
    baseline_penetrations = (dict(initial_collision_penetrations)
                             if initial_collision_penetrations is not None
                             else start_penetrations)
    if initial_collision_cells is not None:
        baseline_penetrations = {cell: depth for cell, depth in baseline_penetrations.items()
                                 if cell in initial_collision_cells}
    origin_x, origin_y = ((float(recovery_origin[0]), float(recovery_origin[1]))
                          if recovery_origin is not None else (x, y))
    initial_collision_cleared = not initial_collision
    clearance_distance = max(0.0, float(initial_collision_clearance_distance))
    point_baseline = footprint_point_penetrations(
        (x, y, yaw), point_obstacles, length, width, padding, point_padding, footprint)
    if point_baseline is None:
        return record_failure('invalid_live_cloud')
    point_collision = bool(point_baseline)
    if point_collision and not allow_initial_collision:
        return record_failure('live_cloud_start')
    point_collision_cleared = not point_collision

    reach = footprint_radius(length, width, padding, footprint)

    def integrate(vx, vy, wz, duration):
        nonlocal x, y, yaw, initial_collision_cleared
        nonlocal point_collision_cleared
        travel = (math.hypot(vx, vy) + abs(wz) * reach) * duration
        count = max(1, math.ceil(duration / resolution), math.ceil(
            travel / max(0.001, float(costmap.metadata.resolution) * 0.5)))
        dt = duration / count
        for _ in range(count):
            midpoint = yaw + wz * dt * 0.5
            x += (math.cos(midpoint) * vx - math.sin(midpoint) * vy) * dt
            y += (math.sin(midpoint) * vx + math.cos(midpoint) * vy) * dt
            yaw += wz * dt
            penetrations = footprint_lethal_penetrations(
                costmap, (x, y, yaw), length, width, padding, collision_cost, footprint)
            if penetrations is None:
                return record_failure('unknown_costmap')
            lethal_cells = frozenset(penetrations)
            if not lethal_cells:
                initial_collision_cleared = True
            else:
                if not (initial_collision and allow_initial_collision and
                        not initial_collision_cleared and
                        lethal_overlap_is_non_deepening(
                            penetrations, baseline_penetrations, baseline_count) and
                        math.hypot(x - origin_x, y - origin_y) <= clearance_distance):
                    deepest = max(penetrations.values(), default=0.0)
                    record_cells(penetrations)
                    return record_failure(
                        'lethal_sweep@%.2f,%.2f:n=%d:depth=%.3f' %
                        (x, y, len(lethal_cells), deepest))
                # Escape permits only non-worsening overlap near the start.
            point_penetrations = footprint_point_penetrations(
                (x, y, yaw), point_obstacles, length, width, padding,
                point_padding, footprint)
            if point_penetrations is None:
                return record_failure('invalid_live_cloud_sweep')
            if not point_penetrations:
                point_collision_cleared = True
            else:
                no_deeper_point_overlap = all(
                    point_penetrations[index] <=
                    point_baseline.get(index, -1.0) + OVERLAP_DEPTH_TOLERANCE
                    for index in point_penetrations)
                if not (point_collision and allow_initial_collision and
                        not point_collision_cleared and
                        set(point_penetrations).issubset(point_baseline) and
                        no_deeper_point_overlap and
                        math.hypot(x - origin_x, y - origin_y) <= clearance_distance):
                    deepest = max(point_penetrations.values(), default=0.0)
                    return record_failure(
                        'live_cloud_sweep@%.2f,%.2f:n=%d:depth=%.3f' %
                        (x, y, len(point_penetrations), deepest))
        return True

    latency = max(0.0, float(response_latency))
    if latency and not integrate(velocity_x, velocity_y, velocity_yaw, latency):
        return False

    # A command is valid for a bounded interval, not until its target speed
    # has eventually been reached. Re-evaluate on every new command. Then
    # include the entire stop; an expired input is never extrapolated forever.
    remaining = max(0.0, float(horizon))
    while remaining > 1e-9:
        dt = min(resolution, remaining)
        next_velocity = motion_step(
            (velocity_x, velocity_y, velocity_yaw), values, acceleration, braking, dt)
        if not integrate((velocity_x + next_velocity[0]) * 0.5,
                         (velocity_y + next_velocity[1]) * 0.5,
                         (velocity_yaw + next_velocity[2]) * 0.5, dt):
            return False
        velocity_x, velocity_y, velocity_yaw = next_velocity
        remaining -= dt

    for _ in range(1000):
        stop_time = max(abs(v) / limit for v, limit in zip(
            (velocity_x, velocity_y, velocity_yaw), braking))
        if stop_time <= 1e-6:
            return True
        dt = min(resolution, stop_time)
        next_velocity = motion_step(
            (velocity_x, velocity_y, velocity_yaw), (0.0, 0.0, 0.0),
            acceleration, braking, dt)
        if not integrate((velocity_x + next_velocity[0]) * 0.5,
                         (velocity_y + next_velocity[1]) * 0.5,
                         (velocity_yaw + next_velocity[2]) * 0.5, dt):
            return False
        velocity_x, velocity_y, velocity_yaw = next_velocity
    return record_failure('braking_iteration_limit')


# Body-frame headings tried for a way out, backing straight out first.
OVERLAP_ESCAPE_HEADINGS = (180.0, 150.0, -150.0, 120.0, -120.0, 90.0, -90.0)


def choose_overlap_escape(costmap, pose, speed=0.05, maximum_distance=0.30, margin=0.05,
                          probe_step=0.01, headings=OVERLAP_ESCAPE_HEADINGS,
                          length=0.74, width=0.66, padding=0.03,
                          point_obstacles=None, point_padding=0.0, footprint=None, **limits):
    """Pick a straight, non-rotating way out of a footprint that overlaps lethal cells.

    A heading qualifies when the footprint is clear within ``maximum_distance`` along
    it, and the whole move, ``margin`` past that point, passes the escape sweep: only
    the cells overlapped now, never deeper, nothing new, live points included.
    Returns the body-frame command (vx, vy, 0) and the distance to drive, or None.
    """
    start = footprint_lethal_penetrations(
        costmap, pose, length, width, padding, footprint=footprint)
    if not start or speed <= 0.0:
        return None
    x, y, yaw = (float(value) for value in pose)
    cosine, sine = math.cos(yaw), math.sin(yaw)
    for heading in headings:
        angle = math.radians(heading)
        body_x, body_y = math.cos(angle), math.sin(angle)
        world_x = cosine * body_x - sine * body_y
        world_y = sine * body_x + cosine * body_y
        cleared_at = None
        distance = probe_step
        while distance <= maximum_distance + 1e-9:
            probe = footprint_lethal_penetrations(
                costmap, (x + world_x * distance, y + world_y * distance, yaw),
                length, width, padding, footprint=footprint)
            if probe is None:
                break
            if not probe:
                cleared_at = distance
                break
            distance += probe_step
        if cleared_at is None:
            continue
        drive = cleared_at + margin
        command = (speed * body_x, speed * body_y, 0.0)
        if command_is_safe(
                costmap, pose, command, horizon=drive / speed, length=length,
                width=width, padding=padding, current_velocity=(0.0, 0.0, 0.0),
                response_latency=0.0, allow_initial_collision=True,
                initial_collision_clearance_distance=cleared_at + probe_step,
                initial_collision_count=len(start),
                initial_collision_penetrations=start, recovery_origin=(x, y),
                point_obstacles=point_obstacles, point_padding=point_padding,
                footprint=footprint, **limits):
            return command, drive
    return None


class OverlapEscape:
    """When to start, and how far to drive, a straight escape from a lethal overlap.

    It starts only after the robot has stood still on the overlap for ``delay``, a
    goal gets at most ``max_attempts`` and attempts are ``retry_seconds`` apart.
    """

    def __init__(self, delay=0.6, max_attempts=3, retry_seconds=2.0):
        self.delay = max(0.0, float(delay))
        self.max_attempts = max(0, int(max_attempts))
        self.retry_seconds = max(0.0, float(retry_seconds))
        self.reset_goal()

    def reset_goal(self):
        self.attempts = 0
        self.last_attempt_at = None
        self.blocked_since = None
        self.cancel()

    def cancel(self):
        self.active = False
        self.origin = None
        self.command = None
        self.distance = 0.0
        self.penetrations = None

    def ready(self, now, overlapping, stopped):
        if not (overlapping and stopped):
            self.blocked_since = None
            return False
        if self.blocked_since is None:
            self.blocked_since = now
        return (not self.active and self.attempts < self.max_attempts and
                now - self.blocked_since >= self.delay and
                (self.last_attempt_at is None or
                 now - self.last_attempt_at >= self.retry_seconds))

    def record_attempt(self, now):
        self.attempts += 1
        self.last_attempt_at = now
        self.blocked_since = None

    def start(self, now, origin, command, distance, penetrations):
        self.record_attempt(now)
        self.active = True
        self.origin = (float(origin[0]), float(origin[1]))
        self.command = tuple(float(value) for value in command)
        self.distance = float(distance)
        self.penetrations = dict(penetrations)

    def travelled(self, pose):
        return math.hypot(pose[0] - self.origin[0], pose[1] - self.origin[1])


# Keep this value identical to the ros2_control kinematics. It makes the
# steering feasibility check predict the same family that reaches hardware.
STEERING_CLAMP_PENALTY = 8.0


def normalize_angle(angle):
    """Return an angle in [-pi, pi)."""
    return (float(angle) + math.pi) % (2.0 * math.pi) - math.pi


def correction_requires_barrier(current, target, translation_threshold, yaw_threshold):
    """Return whether a verified map correction is too large for live blending."""
    translation = math.hypot(float(target[0]) - float(current[0]),
                             float(target[1]) - float(current[1]))
    yaw = abs(normalize_angle(float(target[2]) - float(current[2])))
    return translation > float(translation_threshold) or yaw > float(yaw_threshold)


class StationaryGyroBiasEstimator:
    """Estimate gyro bias only from a stable, verified standstill window.

    Wheels and command decide standstill; the gyro only has to agree with
    itself. The MID-360 gyro's normal noise has a 90th-percentile spread of
    ~0.006 rad/s, so a per-sample spread limit of 0.003 rejected every window and
    left its 0.0084 rad/s yaw bias uncorrected: odom turned ~0.5 deg/s at rest
    and smeared static obstacles (2026-11-12). A window is accepted when the
    medians of its two halves agree, i.e. the rate is steady, not when single
    samples are quiet. The gyro reads in ~0.001 rad/s steps, so the median sits
    on that grid; the bias is a trimmed mean, which yaw integration matches.
    """

    def __init__(self, stationary_duration=1.5, min_samples=30):
        self.stationary_duration = max(0.1, float(stationary_duration))
        self.min_samples = max(3, int(min_samples))
        self.wheel_speed_tolerance = 0.005
        self.command_speed_tolerance = 0.005
        self.gyro_mad_tolerance = 0.008
        self.half_median_tolerance = 0.002
        self.max_bias = 0.05
        self.update_period = 0.25
        self.adaptation_gain = 0.10
        self.samples = deque(maxlen=512)
        self.stationary_since = None
        self.last_estimate = None
        self.bias = (0.0, 0.0, 0.0)
        self.calibrated = False

    def reset_window(self):
        self.samples.clear()
        self.stationary_since = None
        self.last_estimate = None

    def update(self, now, wheel_velocity, command_velocity, gyro):
        values = tuple(wheel_velocity or ()) + tuple(command_velocity or ()) + tuple(gyro or ())
        if len(values) != 9 or not all(math.isfinite(float(value)) for value in values):
            self.reset_window()
            return False
        now = float(now)
        wheel = tuple(map(float, values[:3]))
        command = tuple(map(float, values[3:6]))
        gyro = tuple(map(float, values[6:9]))
        stationary = (
            max(map(abs, wheel)) <= self.wheel_speed_tolerance and
            max(map(abs, command)) <= self.command_speed_tolerance
        )
        if not stationary:
            self.reset_window()
            return False
        if self.stationary_since is None or (
                self.samples and now < self.samples[-1][0]):
            self.reset_window()
            self.stationary_since = now
        self.samples.append((now, gyro))
        if now - self.stationary_since < self.stationary_duration:
            return False
        if len(self.samples) < self.min_samples:
            return False
        if self.last_estimate is not None and now - self.last_estimate < self.update_period:
            return False

        axes = tuple(zip(*(sample for _, sample in self.samples)))
        median = tuple(statistics.median(axis) for axis in axes)
        mad = tuple(statistics.median(abs(value - center) for value in axis)
                    for axis, center in zip(axes, median))
        half = len(axes[0]) // 2
        drift = tuple(abs(statistics.median(axis[:half]) - statistics.median(axis[half:]))
                      for axis in axes)
        if (max(mad) > self.gyro_mad_tolerance or
                max(drift) > self.half_median_tolerance or
                max(map(abs, median)) > self.max_bias):
            return False
        trim = len(axes[0]) // 10
        rate = tuple(statistics.fmean(sorted(axis)[trim:len(axis) - trim]) for axis in axes)

        if self.calibrated:
            self.bias = tuple(
                current + self.adaptation_gain * (measured - current)
                for current, measured in zip(self.bias, rate)
            )
        else:
            self.bias = rate
            self.calibrated = True
        self.last_estimate = now
        return True


def path_tangent(path, x, y, lookahead):
    """Find the heading of a forward sample on a 2-D global path."""
    if len(path) < 2:
        return None
    closest = min(range(len(path)), key=lambda index: (
        (path[index][0] - x) ** 2 + (path[index][1] - y) ** 2))
    start_x, start_y = path[closest]
    previous_x, previous_y = start_x, start_y
    travelled = 0.0
    for next_x, next_y in path[closest + 1:]:
        travelled += math.hypot(next_x - previous_x, next_y - previous_y)
        if travelled >= lookahead:
            return math.atan2(next_y - previous_y, next_x - previous_x)
        previous_x, previous_y = next_x, next_y
    if math.hypot(previous_x - start_x, previous_y - start_y) > 1e-6:
        return math.atan2(previous_y - start_y, previous_x - start_x)
    return None


def path_rejoin_point(path, x, y, forward_distance):
    """Project onto a route and select a point ahead along its arc length.

    Returns ``(cross_track_error, target_x, target_y)``. The target is never
    chosen behind the nearest path projection, even on a curved route.
    """
    if len(path) < 2:
        return None
    lengths = [0.0]
    for (ax, ay), (bx, by) in zip(path, path[1:]):
        lengths.append(lengths[-1] + math.hypot(bx - ax, by - ay))
    best = None
    for index, ((ax, ay), (bx, by)) in enumerate(zip(path, path[1:])):
        dx, dy = bx - ax, by - ay
        squared = dx * dx + dy * dy
        if squared <= 1e-12:
            continue
        factor = max(0.0, min(1.0, ((x - ax) * dx + (y - ay) * dy) / squared))
        px, py = ax + factor * dx, ay + factor * dy
        deviation = math.hypot(x - px, y - py)
        candidate = (deviation, lengths[index] + factor * math.sqrt(squared))
        if best is None or candidate < best:
            best = candidate
    if best is None:
        return None
    target_length = min(lengths[-1], best[1] + max(0.0, forward_distance))
    for index in range(1, len(path)):
        if target_length <= lengths[index]:
            segment = lengths[index] - lengths[index - 1]
            fraction = 0.0 if segment <= 1e-12 else (target_length - lengths[index - 1]) / segment
            ax, ay = path[index - 1]
            bx, by = path[index]
            return best[0], ax + fraction * (bx - ax), ay + fraction * (by - ay)
    return best[0], path[-1][0], path[-1][1]


def advance_se2(current, target, linear_speed, angular_speed, dt):
    """Move an SE(2) correction toward its latest target without overshoot.

    RTAB-Map produces discrete, globally corrected ``map -> odom`` poses.
    This function preserves every target but rate-limits how quickly the
    externally visible transform approaches it. Translation uses a bounded
    Euclidean step; yaw follows the shortest angular direction.
    """
    cx, cy, cyaw = (float(value) for value in current)
    tx, ty, tyaw = (float(value) for value in target)
    maximum_linear_step = max(0.0, float(linear_speed) * max(0.0, float(dt)))
    maximum_angular_step = max(0.0, float(angular_speed) * max(0.0, float(dt)))

    dx = tx - cx
    dy = ty - cy
    distance = math.hypot(dx, dy)
    if distance > maximum_linear_step and distance > 0.0:
        scale = maximum_linear_step / distance
        cx += dx * scale
        cy += dy * scale
    else:
        cx, cy = tx, ty

    yaw_error = normalize_angle(tyaw - cyaw)
    yaw_step = min(abs(yaw_error), maximum_angular_step)
    cyaw = normalize_angle(cyaw + math.copysign(yaw_step, yaw_error))
    return (cx, cy, cyaw)


def _limit_vector(x, y, limit):
    magnitude = math.hypot(x, y)
    if magnitude > limit > 0.0:
        scale = limit / magnitude
        return x * scale, y * scale
    return x, y


def clamp_navigation_speed(requested, minimum, maximum):
    """Keep a runtime navigation speed request inside its configured range."""
    lower = max(0.0, float(minimum))
    upper = max(lower, float(maximum))
    return min(upper, max(lower, float(requested)))


def clamp_navigation_yaw_speed(requested, minimum, maximum):
    """Clamp a positive chassis yaw-speed limit without changing its sign."""
    return clamp_navigation_speed(requested, minimum, maximum)


class PerceptionSpeedGuard:
    """Last line behind MPPI: a command may not outrun what the LiDAR can see.

    Motion direction is measured from the chassis front. Inside the clear angle
    the command passes; from there to the visible angle the allowed speed falls
    to edge_speed; past it, into the blind sector, only blind_speed remains: backing
    up stays possible when it is needed, slowly. Direction and curvature are kept.
    """

    def __init__(self, clear_angle_deg, visible_angle_deg, edge_speed, blind_speed):
        self.clear_angle = math.radians(float(clear_angle_deg))
        self.visible_angle = math.radians(float(visible_angle_deg))
        self.edge_speed = max(0.0, float(edge_speed))
        self.blind_speed = max(0.0, float(blind_speed))

    def allowed_speed(self, phi, cap):
        if phi <= self.clear_angle:
            return cap
        if phi > self.visible_angle:
            return min(cap, self.blind_speed)
        edge = min(cap, self.edge_speed)
        t = (phi - self.clear_angle) / max(self.visible_angle - self.clear_angle, 1e-6)
        return cap + t * (edge - cap)

    def limit(self, vx, vy, wz, cap):
        speed = math.hypot(vx, vy)
        if speed <= 0.0:
            return vx, vy, wz
        allowed = self.allowed_speed(abs(math.atan2(vy, vx)), cap)
        if speed <= allowed:
            return vx, vy, wz
        scale = allowed / speed
        return vx * scale, vy * scale, wz * scale


class ModuleDeadbandGate:
    """Stop a navigation command the wheel modules would not execute anyway.

    The swerve controller ignores a module whose speed is below its
    module_speed_deadband. A command that hovers at that threshold makes the
    modules pulse on and off, and each stop rebounds the wheels backwards: the
    chassis jerks back and forth in place. Gate on the fastest module of the
    whole command (not per axis, so a small sideways correction while cruising
    passes untouched): below the deadband the command becomes zero, and after
    such a stop it must stay above the deadband for `resume_cycles` cycles
    before it is passed again. Commands are never lifted.
    """

    def __init__(self, deadband, half_wheelbase, half_track, resume_cycles=3):
        self.deadband = max(0.0, float(deadband))
        self.modules = [(sx * float(half_wheelbase), sy * float(half_track))
                        for sx in (1.0, -1.0) for sy in (1.0, -1.0)]
        self.resume_cycles = max(1, int(resume_cycles))
        self.stopped = True
        self.above = 0

    def module_speed(self, vx, vy, wz):
        return max(math.hypot(vx - wz * y, vy + wz * x) for x, y in self.modules)

    def update(self, vx, vy, wz):
        if self.deadband <= 0.0:
            return vx, vy, wz
        if self.module_speed(vx, vy, wz) < self.deadband:
            self.stopped = True
            self.above = 0
            return 0.0, 0.0, 0.0
        if self.stopped:
            self.above += 1
            if self.above < self.resume_cycles:
                return 0.0, 0.0, 0.0
            self.stopped = False
        return vx, vy, wz


def scale_command(command, scale):
    """Scale all planar command components for a bounded degraded mode."""
    factor = min(1.0, max(0.0, float(scale)))
    return tuple(float(value) * factor for value in command)


def swerve_module_speeds(command, half_wheelbase, half_track):
    """Return the four wheel speeds for a chassis twist and module layout."""
    vx, vy, wz = (float(value) for value in command)
    half_wheelbase = float(half_wheelbase)
    half_track = float(half_track)
    return tuple(
        math.hypot(vx - wz * sy * half_track,
                    vy + wz * sx * half_wheelbase)
        for sx in (1.0, -1.0) for sy in (1.0, -1.0))


def swerve_peak_module_speed(command, half_wheelbase, half_track):
    """Return the fastest wheel speed for a chassis twist and module layout."""
    return max(swerve_module_speeds(command, half_wheelbase, half_track))


def minimum_executable_swerve_command(
        command, deadband, half_wheelbase, half_track,
        margin=1.25, maximum_scale=3.0):
    """Raise a small nonzero twist just above the module deadband.

    Returns None for zero commands, already executable commands, invalid
    geometry, or commands that would need an excessive scale factor. The
    caller must validate the returned twist against the live collision model.
    """
    values = tuple(float(value) for value in command)
    threshold = max(0.0, float(deadband))
    if (len(values) != 3 or not all(math.isfinite(value) for value in values) or
            threshold <= 0.0):
        return None
    peak = swerve_peak_module_speed(values, half_wheelbase, half_track)
    if not math.isfinite(peak) or peak <= 1e-9 or peak >= threshold:
        return None
    target = threshold * max(1.0, float(margin))
    active_speeds = [speed for speed in swerve_module_speeds(
        values, half_wheelbase, half_track) if speed > 1e-6]
    if not active_speeds:
        return None
    scale = max(target / speed for speed in active_speeds)
    if scale > max(1.0, float(maximum_scale)):
        return None
    return tuple(value * scale for value in values)


class CollisionSafeScaleSearch:
    """Try one lower-speed collision check per control callback."""

    def __init__(self, minimum_edge_speed=0.02, yaw_radius=0.47, samples=8):
        self.minimum_edge_speed = max(0.0, float(minimum_edge_speed))
        self.yaw_radius = max(0.0, float(yaw_radius))
        self.samples = max(2, int(samples))
        self.step = 1.0 / self.samples
        self.reset()

    def reset(self):
        self.reference = None
        self.next_scale = (self.samples - 1) / self.samples
        self.safe_scale = None

    def next_candidate(self, command):
        command = tuple(float(value) for value in command)
        if len(command) != 3 or not all(math.isfinite(value) for value in command):
            self.reset()
            return None
        if self.reference is None or not command_direction_compatible(
                self.reference, command):
            self.reset()
            self.reference = command

        scale = (self.safe_scale if self.safe_scale is not None
                 else self.next_scale)
        edge_speed = max(math.hypot(command[0], command[1]),
                         abs(command[2]) * self.yaw_radius)
        if scale <= 0.0 or edge_speed * scale < self.minimum_edge_speed:
            return None
        return scale_command(command, scale), scale

    def record_result(self, command, scale, safe):
        self.reference = tuple(float(value) for value in command)
        if safe:
            self.safe_scale = float(scale)
            self.next_scale = float(scale)
        else:
            self.safe_scale = None
            self.next_scale = float(scale) - self.step


class LowSpeedHeadingFilter:
    """Low-pass the travel direction and yaw rate of slow navigation commands.

    At low speed a few cm/s of residual lateral or yaw-rate noise from the
    sampling controller turns into several degrees of wheel steering. The
    speed magnitude passes unchanged; only the direction of travel and the
    yaw rate are filtered, fully below ``full_filter_speed`` and fading out
    by ``release_speed``. Direction changes larger than ``maximum_filtered_turn``
    are deliberate manoeuvres and pass immediately.
    """

    def __init__(self, time_constant=0.50, yaw_time_constant=0.50,
                 full_filter_speed=0.25, release_speed=0.40, stop_speed=0.02,
                 maximum_filtered_turn=1.20, input_timeout=0.25):
        self.time_constant = max(0.0, float(time_constant))
        self.yaw_time_constant = max(0.0, float(yaw_time_constant))
        self.full_filter_speed = float(full_filter_speed)
        self.release_speed = max(self.full_filter_speed + 1e-6, float(release_speed))
        self.stop_speed = max(0.0, float(stop_speed))
        self.maximum_filtered_turn = max(0.0, float(maximum_filtered_turn))
        self.input_timeout = max(0.0, float(input_timeout))
        self.reset()

    def reset(self):
        self.heading = None
        self.yaw_rate = 0.0
        self.stamp = None

    def _weight(self, speed):
        return min(1.0, max(0.0, (self.release_speed - speed) /
                            (self.release_speed - self.full_filter_speed)))

    @staticmethod
    def _gain(dt, time_constant, weight):
        if time_constant <= 0.0 or dt <= 0.0:
            return 1.0
        return 1.0 - weight * (1.0 - dt / (time_constant + dt))

    def update(self, now, command):
        vx, vy, wz = (float(value) for value in command)
        if not all(math.isfinite(value) for value in (vx, vy, wz)):
            self.reset()
            return (0.0, 0.0, 0.0)
        now = float(now)
        stale = self.stamp is None or now - self.stamp > self.input_timeout
        dt = 0.0 if stale else max(0.0, now - self.stamp)
        self.stamp = now
        speed = math.hypot(vx, vy)
        if speed < self.stop_speed:
            # Stopped or turning in place: no travel direction to keep.
            self.heading = None
            self.yaw_rate = wz
            return (vx, vy, wz)
        direction = math.atan2(vy, vx)
        if stale or self.heading is None:
            self.heading = direction
            self.yaw_rate = wz
            return (vx, vy, wz)
        weight = self._weight(speed)
        error = normalize_angle(direction - self.heading)
        if abs(error) > self.maximum_filtered_turn:
            self.heading = direction
        else:
            self.heading = normalize_angle(
                self.heading + self._gain(dt, self.time_constant, weight) * error)
        self.yaw_rate += self._gain(dt, self.yaw_time_constant, weight) * (wz - self.yaw_rate)
        return (speed * math.cos(self.heading), speed * math.sin(self.heading), self.yaw_rate)


class GuardBrakingRamp:
    """Brake the final command along a ramp instead of stepping it to zero.

    ``brake`` lowers the last output at the configured deceleration and keeps
    its direction. ``follow`` passes commands through, except right after a
    brake: then any axis that speeds up is limited by the acceleration, and
    for ``hold_seconds`` it may not exceed the braked speed. Decreases always
    pass immediately, so upstream stops are never delayed.
    """

    def __init__(self, linear_deceleration=0.30, angular_deceleration=0.50,
                 linear_acceleration=0.30, angular_acceleration=0.50,
                 hold_seconds=0.40, nominal_period=0.05):
        self.linear_deceleration = max(0.01, float(linear_deceleration))
        self.angular_deceleration = max(0.01, float(angular_deceleration))
        self.linear_acceleration = max(0.01, float(linear_acceleration))
        self.angular_acceleration = max(0.01, float(angular_acceleration))
        self.hold_seconds = max(0.0, float(hold_seconds))
        self.nominal_period = max(0.001, float(nominal_period))
        self.reset()

    def reset(self, command=(0.0, 0.0, 0.0)):
        self.output = tuple(float(value) for value in command)
        self.recovering = False
        self.hold_until = None
        self.stamp = None

    def _dt(self, now):
        dt = self.nominal_period if self.stamp is None else float(now) - self.stamp
        self.stamp = float(now)
        return min(0.10, max(0.0, dt))

    def brake(self, now):
        dt = self._dt(now)
        vx, vy, wz = self.output
        speed = math.hypot(vx, vy)
        reduced = max(0.0, speed - self.linear_deceleration * dt)
        scale = reduced / speed if speed > 1e-9 else 0.0
        step = self.angular_deceleration * dt
        wz = math.copysign(max(0.0, abs(wz) - step), wz)
        self.output = (vx * scale, vy * scale, wz)
        self.recovering = True
        self.hold_until = float(now) + self.hold_seconds
        return self.output

    def follow(self, now, target):
        target = tuple(float(value) for value in target)
        dt = self._dt(now)
        if not self.recovering:
            self.output = target
            return self.output
        if self.hold_until is not None and float(now) < self.hold_until:
            speed = math.hypot(self.output[0], self.output[1])
            target_speed = math.hypot(target[0], target[1])
            if target_speed > speed:
                scale = speed / target_speed if target_speed > 1e-9 else 0.0
                target = (target[0] * scale, target[1] * scale, target[2])
            if abs(target[2]) > abs(self.output[2]):
                target = (target[0], target[1], math.copysign(abs(self.output[2]), target[2]))
        limits = (self.linear_acceleration * dt,) * 2 + (self.angular_acceleration * dt,)
        output = []
        for current, wanted, limit in zip(self.output, target, limits):
            if wanted == 0.0 or (wanted * current > 0.0 and abs(wanted) <= abs(current)):
                output.append(wanted)
            else:
                output.append(current + max(-limit, min(limit, wanted - current)))
        self.output = tuple(output)
        held = self.hold_until is not None and float(now) < self.hold_until
        if not held and all(abs(a - b) <= 1e-6 for a, b in zip(self.output, target)):
            self.recovering = False
        return self.output


class CollisionApproachPolicy:
    """Request periodic global replans while preserving safe local commands."""

    def __init__(self, compression_ratio=0.65, minimum_requested_speed=0.06,
                 local_avoidance_seconds=1.00, retry_seconds=3.0):
        self.compression_ratio = max(0.0, min(1.0, float(compression_ratio)))
        self.minimum_requested_speed = max(0.0, float(minimum_requested_speed))
        self.local_avoidance_seconds = max(0.0, float(local_avoidance_seconds))
        self.retry_seconds = max(0.1, float(retry_seconds))
        self.clamped_since = None
        self.last_replan = None

    def reset(self):
        self.clamped_since = None
        self.last_replan = None

    def update(self, now, requested, permitted, active):
        if not active or requested is None:
            self.reset()
            return 'clear'
        requested_speed = math.hypot(requested[0], requested[1])
        permitted_speed = math.hypot(permitted[0], permitted[1])
        clamped = (requested_speed >= self.minimum_requested_speed and
                   permitted_speed < requested_speed * self.compression_ratio)
        if not clamped:
            self.reset()
            return 'clear'
        if self.clamped_since is None:
            self.clamped_since = now
        elapsed = now - self.clamped_since
        if elapsed < self.local_avoidance_seconds:
            return 'approach'
        if self.last_replan is None or now - self.last_replan >= self.retry_seconds:
            self.last_replan = now
            return 'replan'
        return 'approach'


def advance_twist_continuity(current, target, max_linear_acceleration,
                             max_angular_acceleration, max_direction_rate, dt,
                             held_direction=None):
    """Limit twist magnitude changes and slew translation-bearing changes.

    Direction slew applies only while already moving. A zero request is a stop,
    and a new command after a stop can choose its bearing immediately.
    """
    target = tuple(float(value) for value in target)
    if not all(math.isfinite(value) for value in target):
        return (0.0, 0.0, 0.0)
    dt = max(0.0, float(dt))
    target_speed = math.hypot(target[0], target[1])
    current_speed = math.hypot(current[0], current[1])
    scale = 1.0
    if target_speed > 1e-9:
        scale = min(scale, (current_speed + max_linear_acceleration * dt) / target_speed)
    if abs(target[2]) > 1e-9:
        # On a yaw reversal start the new direction from zero magnitude.
        current_yaw = abs(current[2]) if current[2] * target[2] > 0.0 else 0.0
        scale = min(scale, (current_yaw + max_angular_acceleration * dt) / abs(target[2]))
    scale = max(0.0, scale)
    if target_speed <= 1e-9:
        return (0.0, 0.0, target[2] * scale)

    direction = math.atan2(target[1], target[0])
    if current_speed > 0.02 and max_direction_rate > 0.0:
        current_direction = math.atan2(current[1], current[0])
        direction_error = normalize_angle(direction - current_direction)
        if abs(direction_error) > math.pi / 2.0:
            return (0.0, 0.0, target[2] * scale)
        maximum_change = max(0.0, float(max_direction_rate)) * dt
        direction = current_direction + max(
            -maximum_change, min(maximum_change, direction_error))

    speed = target_speed * scale
    return (speed * math.cos(direction), speed * math.sin(direction),
            target[2] * scale)


class DirectionChangeConfirmation:
    """Require a large translation-bearing change to persist before switching."""

    def __init__(self, confirmation_seconds=0.20, switch_angle=math.pi / 2.0,
                 consistency_angle=0.35):
        self.confirmation_seconds = max(0.0, float(confirmation_seconds))
        self.switch_angle = max(0.0, float(switch_angle))
        self.consistency_angle = max(0.0, float(consistency_angle))
        self.pending_since = None
        self.origin_direction = None
        self.pending_direction = None

    def reset(self):
        self.pending_since = None
        self.origin_direction = None
        self.pending_direction = None

    def update(self, now, current, target):
        current_speed = math.hypot(float(current[0]), float(current[1]))
        target_speed = math.hypot(float(target[0]), float(target[1]))
        if target_speed <= 0.02:
            self.reset()
            return False

        target_direction = math.atan2(float(target[1]), float(target[0]))
        if self.pending_since is not None:
            if abs(normalize_angle(
                    target_direction - self.origin_direction)) <= self.consistency_angle:
                self.reset()
                return False
            if abs(normalize_angle(
                    target_direction - self.pending_direction)) > self.consistency_angle:
                self.pending_since = float(now)
                self.pending_direction = target_direction
                return True
            if float(now) - self.pending_since < self.confirmation_seconds:
                return True
            self.reset()
            return False

        if current_speed <= 0.02:
            return False
        current_direction = math.atan2(float(current[1]), float(current[0]))
        if abs(normalize_angle(target_direction - current_direction)) <= self.switch_angle:
            return False

        self.pending_since = float(now)
        self.origin_direction = current_direction
        self.pending_direction = target_direction
        return True


def _swerve_angle_error(command, actual_angles, module_positions, wheel_deadband=0.005,
                        solution_angles=None, switch_margin=0.22):
    """Return the smallest achievable worst steering error for a chassis twist."""
    vx, vy, wz = (float(value) for value in command)
    errors = []
    if solution_angles is None or len(solution_angles) != len(actual_angles):
        solution_angles = actual_angles
    for actual, previous, (module_x, module_y) in zip(
            actual_angles, solution_angles, module_positions):
        wheel_x = vx - wz * module_y
        wheel_y = vy + wz * module_x
        if math.hypot(wheel_x, wheel_y) < wheel_deadband:
            continue
        desired = math.atan2(wheel_y, wheel_x)
        candidates = []
        for reverse in (False, True):
            target = desired + (math.pi if reverse else 0.0)
            target = math.atan2(math.sin(target), math.cos(target))
            delta = math.atan2(
                math.sin(target - float(actual)), math.cos(target - float(actual)))
            unbounded = float(actual) + delta
            bounded = max(-math.pi * 0.5, min(math.pi * 0.5, unbounded))
            clamp_error = abs(unbounded - bounded)
            turn_cost = abs(delta)
            candidates.append((
                turn_cost + STEERING_CLAMP_PENALTY * clamp_error,
                bounded,
            ))
        previous_index = min(range(2), key=lambda index: abs(math.atan2(
            math.sin(candidates[index][1] - float(previous)),
            math.cos(candidates[index][1] - float(previous)))))
        other_index = 1 - previous_index
        best = candidates[other_index] if (
            candidates[other_index][0] + switch_margin <
            candidates[previous_index][0]) else candidates[previous_index]
        errors.append(abs(math.atan2(
            math.sin(best[1] - float(actual)), math.cos(best[1] - float(actual)))))
    return max(errors, default=0.0)


def limit_twist_to_steering_feedback(
        current, target, actual_angles, module_positions, safe_angle_error,
        alignment_probe_speed=0.01, turning_radius=0.35, solution_angles=None):
    """Blend a full holonomic twist until every module can track it safely."""
    if len(actual_angles) != len(module_positions):
        return tuple(float(value) for value in target)

    current = tuple(float(value) for value in current)
    target = tuple(float(value) for value in target)
    limit = max(0.0, float(safe_angle_error))
    if _swerve_angle_error(
            current, actual_angles, module_positions, solution_angles=solution_angles) > limit + 1e-6:
        return current

    def blend(factor):
        return tuple(a + (b - a) * factor for a, b in zip(current, target))

    if _swerve_angle_error(
            target, actual_angles, module_positions, solution_angles=solution_angles) <= limit:
        return target

    current_norm = math.hypot(current[0], current[1]) + abs(current[2]) * turning_radius
    target_norm = math.hypot(target[0], target[1]) + abs(target[2]) * turning_radius
    if current_norm < 0.005 and target_norm >= 0.005:
        factor = min(1.0, max(0.0, float(alignment_probe_speed)) / target_norm)
        return tuple(value * factor for value in target)

    lower = 0.0
    upper = 1.0
    for _ in range(18):
        midpoint = (lower + upper) * 0.5
        if _swerve_angle_error(
                blend(midpoint), actual_angles, module_positions,
                solution_angles=solution_angles) <= limit:
            lower = midpoint
        else:
            upper = midpoint
    return blend(lower)


def advance_damped_se2(
        current, velocity, target, response_frequency,
        max_linear_speed, max_angular_speed,
        max_linear_acceleration, max_angular_acceleration, dt):
    """Advance an SE(2) target with critically damped, bounded motion.

    The latest RTAB-Map correction is always the target.  Unlike a pure rate
    limiter, this keeps correction velocity continuous when that target changes.
    """
    cx, cy, cyaw = current
    vx, vy, vyaw = velocity
    tx, ty, tyaw = target
    dt = max(0.0, float(dt))
    omega = max(0.0, float(response_frequency))

    error_x = tx - cx
    error_y = ty - cy
    accel_x = omega * omega * error_x - 2.0 * omega * vx
    accel_y = omega * omega * error_y - 2.0 * omega * vy
    accel_x, accel_y = _limit_vector(accel_x, accel_y, max_linear_acceleration)
    vx, vy = _limit_vector(vx + accel_x * dt, vy + accel_y * dt, max_linear_speed)
    next_x = cx + vx * dt
    next_y = cy + vy * dt
    if error_x * (tx - next_x) + error_y * (ty - next_y) <= 0.0 and (error_x or error_y):
        next_x, next_y, vx, vy = tx, ty, 0.0, 0.0

    yaw_error = normalize_angle(tyaw - cyaw)
    yaw_acceleration = omega * omega * yaw_error - 2.0 * omega * vyaw
    yaw_acceleration = max(
        -max_angular_acceleration, min(max_angular_acceleration, yaw_acceleration))
    vyaw = max(-max_angular_speed, min(max_angular_speed, vyaw + yaw_acceleration * dt))
    next_yaw = normalize_angle(cyaw + vyaw * dt)
    if yaw_error * normalize_angle(tyaw - next_yaw) <= 0.0 and yaw_error:
        next_yaw, vyaw = normalize_angle(tyaw), 0.0

    return (next_x, next_y, next_yaw), (vx, vy, vyaw)


class CommandArbiter:
    """Manual commands preempt navigation commands while they are fresh."""

    def __init__(self, manual_timeout, navigation_timeout):
        self.manual_timeout = float(manual_timeout)
        self.navigation_timeout = float(navigation_timeout)
        self.manual = None
        self.navigation = None

    def update_manual(self, command, stamp):
        self.manual = (tuple(command), float(stamp))

    def update_navigation(self, command, stamp):
        self.navigation = (tuple(command), float(stamp))

    @staticmethod
    def _fresh(entry, now, timeout):
        return entry is not None and now - entry[1] <= timeout

    def select(self, now, allow_navigation=True):
        if self._fresh(self.manual, now, self.manual_timeout):
            return self.manual[0], 'manual'
        if allow_navigation and self._fresh(self.navigation, now, self.navigation_timeout):
            return self.navigation[0], 'navigation'
        return (0.0, 0.0, 0.0), 'stale'


class LocalizationGate:
    """Only a current map pose authorizes map-frame Nav2 velocity."""

    def __init__(self, timeout):
        self.timeout = float(timeout)
        self.state = 'uninitialized'
        self.stamp = None

    def update(self, state, stamp):
        self.state = str(state)
        self.stamp = float(stamp)

    def allow_navigation(self, now):
        # RTAB-Map emits global constraints sparsely and propagates the last
        # accepted map pose with odometry between them.
        # An RViz initial pose is a usable operator seed once the monitor has
        # verified fresh sensors and map->odom TF. It must not be reported as
        # a successful RTAB-Map match, but it should not deadlock Nav2 either.
        return (self.state in ('global', 'tracking', 'initializing', 'odom_tracking') and self.stamp is not None and
                now - self.stamp <= self.timeout)


def localization_state(now, last_odom, last_cloud, last_info, last_match, manual_pose_received,
                       transform_available, transform_age, sensor_timeout,
                       info_timeout, match_timeout, transform_timeout,
                       tracking_timeout=15.0, require_fresh_info=False):
    """Classify the current map pose without conflating it with safety state.

    ``global`` means RTAB-Map has accepted a recent map match in this run.
    ``tracking`` means the last accepted map match is being propagated by
    RTAB-Map's odometry between global constraints. Fresh odometry, sensor
    data, RTAB-Map info and map->odom TF are the watchdog in this state; a new
    loop/proximity event is intentionally not required at a fixed cadence.
    ``initializing`` means an operator supplied a search prior through RViz,
    but RTAB-Map has not yet verified it against stored sensor data.
    """
    if last_odom is None or last_cloud is None:
        return 'lost' if (last_match is not None or manual_pose_received) else 'uninitialized'
    if now - last_odom > sensor_timeout or now - last_cloud > sensor_timeout:
        return 'lost'
    if last_info is None:
        # Before the first RTAB-Map observation has been processed, there is
        # no localization result to use yet. Once a map match exists, Info is
        # not a heartbeat: RTAB-Map only publishes it when it processes a new
        # observation, and a stationary robot may legitimately have long gaps.
        return 'lost' if (last_match is not None or manual_pose_received) else 'searching'
    if now - last_info > info_timeout:
        # A stationary localized robot can legitimately have no new RTAB-Map
        # observation. During an active navigation command, however, stale
        # Info means map->odom is only an old correction and must not keep
        # authorizing motion.
        if require_fresh_info:
            return 'lost'
        if last_match is None and not manual_pose_received:
            return 'searching'
    if not transform_available:
        return 'lost' if (last_match is not None or manual_pose_received) else 'searching'
    if transform_age is None or transform_age > transform_timeout:
        return 'lost' if (last_match is not None or manual_pose_received) else 'searching'
    if last_match is not None and now - last_match <= match_timeout:
        return 'global'
    if manual_pose_received:
        return 'initializing'
    # ICP propagates the already accepted map pose between sparse proximity or
    # loop matches. RTAB-Map does not emit a new global constraint at a fixed
    # cadence (especially while stationary), so freshness of the live pose
    # inputs above is the correct watchdog. A positive timeout remains
    # supported for deployments that explicitly want a bounded tracking mode;
    # zero disables only this redundant match-age cutoff.
    if last_match is not None and (tracking_timeout <= 0.0 or
                                   now - last_match <= tracking_timeout):
        return 'tracking'
    return 'lost' if last_match is not None else 'searching'


def default_maps_root():
    """Store maps under the active user's ROS home, independent of workspace location."""
    ros_home = os.environ.get('ROS_HOME') or str(Path.home() / '.ros')
    return str((Path(ros_home).expanduser() / 'openflex_rtabmap' / 'maps').resolve())


def map_paths(maps_root, map_id):
    map_id = str(map_id)
    if not re.fullmatch(r'[A-Za-z0-9_-]+', map_id):
        raise ValueError('map_id may contain only letters, numbers, underscores and hyphens')
    root = Path(maps_root).expanduser().resolve() / map_id
    export = root / 'export'
    navigation = root / 'navigation'
    return {
        'root': str(root),
        'database': str(root / f'{map_id}.db'),
        'export': str(export),
        'pgm': str(export / f'{map_id}.pgm'),
        'yaml': str(export / f'{map_id}.yaml'),
        'lidar': str(export / f'{map_id}_lidar.ply'),
        'rgbd': str(export / f'{map_id}_rgbd.ply'),
        'octomap': str(export / f'{map_id}.bt'),
        'mesh': str(export / f'{map_id}.obj'),
        'navigation': str(navigation),
        'keepout_yaml': str(navigation / 'keepout.yaml'),
        'speed_limit_yaml': str(navigation / 'speed_limit.yaml'),
        'map_info': str(root / 'map_info.yaml'),
    }


# Sensors a map was built with. camera maps hold D435i RGB-D images and visual
# words next to the Livox scans; lidar maps hold Livox scans only, so they
# support only LiDAR localization and navigation.
MAP_SENSOR_MODES = ('camera', 'lidar')


def normalize_sensor_mode(mode):
    mode = str(mode).strip().lower()
    if mode not in MAP_SENSOR_MODES:
        raise ValueError('sensor_mode must be one of %s, not %r' % (', '.join(MAP_SENSOR_MODES), mode))
    return mode


def read_map_sensor_mode(paths):
    """Sensor mode recorded in map_info.yaml; maps without one predate it and used the camera."""
    try:
        text = Path(paths['map_info']).read_text(encoding='utf-8')
    except FileNotFoundError:
        return 'camera'
    data = yaml.safe_load(text) or {}
    if not isinstance(data, dict) or 'sensor_mode' not in data:
        raise ValueError('%s has no sensor_mode' % paths['map_info'])
    return normalize_sensor_mode(data['sensor_mode'])


def write_map_sensor_mode(paths, mode):
    mode = normalize_sensor_mode(mode)
    Path(paths['map_info']).parent.mkdir(parents=True, exist_ok=True)
    Path(paths['map_info']).write_text('sensor_mode: %s\n' % mode, encoding='utf-8')


def check_mapping_sensor_mode(paths, mode):
    """Refuse to extend an existing database with a different sensor mode."""
    mode = normalize_sensor_mode(mode)
    if not os.path.isfile(paths['database']):
        return mode
    recorded = read_map_sensor_mode(paths)
    if recorded != mode:
        raise RuntimeError(
            'Map %s was built with sensor_mode=%s; continuing it with sensor_mode=%s would mix '
            'nodes with and without camera data in one database. Use sensor_mode:=%s, or a new map_id.' %
            (paths['database'], recorded, mode, recorded))
    return mode


def navigation_sensor_mode(requested, map_mode):
    """(mode, note): a lidar map has no visual data, so it always runs in lidar mode."""
    requested = normalize_sensor_mode(requested)
    map_mode = normalize_sensor_mode(map_mode)
    if map_mode == 'lidar' and requested != 'lidar':
        return 'lidar', ('map was built with sensor_mode=lidar (no camera data); '
                         'using sensor_mode=lidar instead of %s' % requested)
    return requested, ''


def export_commands(paths, sensor_mode='camera'):
    database = paths['database']
    export_dir = paths['export']
    camera = normalize_sensor_mode(sensor_mode) == 'camera'
    # rtabmap-export uses the database as its positional final argument.
    # The first command is always the Nav2 grid (callers rely on that). The
    # RGB-D cloud and the mesh are built from depth images, which a lidar map
    # does not have.
    commands = [
        ['rtabmap-export', '--map', '--opt', '2', '--output_dir', export_dir,
         '--output', Path(paths['pgm']).stem, database],
        ['rtabmap-export', '--cloud', '--scan', '--opt', '2', '--voxel', '0.05',
         '--output_dir', export_dir, '--output', Path(paths['lidar']).stem, database],
        ['rtabmap-export', '--cloud', '--opt', '2', '--voxel', '0.03',
         '--output_dir', export_dir, '--output', Path(paths['rgbd']).stem, database],
        ['rtabmap-export', '--cloud', '--scan', '--octomap', '--opt', '2',
         '--output_dir', export_dir, '--output', Path(paths['octomap']).stem, database],
        ['rtabmap-export', '--mesh', '--opt', '2', '--voxel', '0.05',
         '--output_dir', export_dir, '--output', Path(paths['mesh']).stem, database],
    ]
    if not camera:
        commands = [command for command in commands
                    if Path(paths['rgbd']).stem not in command and '--mesh' not in command]
    return commands
