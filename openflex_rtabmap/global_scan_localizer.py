"""Global 2-D laser-to-map initializer for RTAB-Map or AMCL.

This node performs one deterministic full-map scan correlation at startup and
publishes the winning pose as an initial search prior. It never publishes TF
or velocity commands; the owning localization system must still verify and
publish the final map->odom correction.
"""

import math
import threading
import time

import cv2
import numpy as np
import rclpy
import yaml
from geometry_msgs.msg import PoseWithCovarianceStamped
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String


def _yaw_quaternion(yaw):
    return (0.0, 0.0, math.sin(yaw * 0.5), math.cos(yaw * 0.5))


class GlobalScanLocalizer(Node):
    def __init__(self):
        super().__init__('global_scan_localizer')
        self.declare_parameter('map_yaml', '')
        self.declare_parameter('scan_topic', '/rtabmap/scan')
        self.declare_parameter('publish_topic', '/initialpose')
        self.declare_parameter('map_frame', 'map')
        self.declare_parameter('search_interval', 6.0)
        self.declare_parameter('min_score', 0.65)
        self.declare_parameter('min_margin', 0.04)
        # These are deliberately coarse enough to bound the startup search on
        # the robot CPU. The fine pass below recovers centimetre-level pose.
        self.declare_parameter('coarse_xy_step', 0.35)
        self.declare_parameter('coarse_yaw_step_deg', 15.0)
        self.declare_parameter('fine_xy_radius', 0.30)
        self.declare_parameter('fine_xy_step', 0.05)
        self.declare_parameter('fine_yaw_radius_deg', 15.0)
        self.declare_parameter('fine_yaw_step_deg', 2.0)
        self.declare_parameter('max_scan_points', 96)
        self.declare_parameter('max_coarse_seeds', 4)

        self.map_yaml = str(self.get_parameter('map_yaml').value)
        self.scan_topic = str(self.get_parameter('scan_topic').value)
        self.map_frame = str(self.get_parameter('map_frame').value)
        self.search_interval = float(self.get_parameter('search_interval').value)
        self.min_score = float(self.get_parameter('min_score').value)
        self.min_margin = float(self.get_parameter('min_margin').value)
        self.running = False
        self.initialized = False
        self.latest_scan = None
        self.last_search = 0.0
        self.lock = threading.Lock()

        self.publisher = self.create_publisher(
            PoseWithCovarianceStamped,
            str(self.get_parameter('publish_topic').value),
            2,
        )
        self.status_publisher = self.create_publisher(String, '/rtabmap/global_scan_localization', 2)
        self.create_subscription(LaserScan, self.scan_topic, self.on_scan, 2)
        self.create_timer(0.5, self.tick)

        self.occupancy, self.resolution, self.origin_x, self.origin_y = self._load_map()
        self.height, self.width = self.occupancy.shape
        self.get_logger().info(
            'global scan localizer loaded %dx%d map at %.3f m/cell' %
            (self.width, self.height, self.resolution))

    def _load_map(self):
        if not self.map_yaml:
            raise RuntimeError('map_yaml is required')
        with open(self.map_yaml, 'r', encoding='ascii') as stream:
            config = yaml.safe_load(stream)
        image_path = str(config['image'])
        if not image_path.startswith('/'):
            image_path = str(__import__('pathlib').Path(self.map_yaml).parent / image_path)
        image = cv2.imread(image_path, cv2.IMREAD_GRAYSCALE)
        if image is None:
            raise RuntimeError('cannot load occupancy image: %s' % image_path)
        occupied = image < 100
        origin = config.get('origin', [0.0, 0.0, 0.0])
        return occupied, float(config['resolution']), float(origin[0]), float(origin[1])

    def on_scan(self, message):
        ranges = np.asarray(message.ranges, dtype=np.float32)
        angles = message.angle_min + np.arange(ranges.size, dtype=np.float32) * message.angle_increment
        valid = np.isfinite(ranges) & (ranges >= max(0.20, message.range_min))
        valid &= ranges <= min(8.0, message.range_max)
        indices = np.flatnonzero(valid)
        max_points = int(self.get_parameter('max_scan_points').value)
        stride = max(1, int(math.ceil(indices.size / max_points)))
        indices = indices[::stride]
        if indices.size < 30:
            return
        with self.lock:
            self.latest_scan = (ranges[indices].astype(np.float32), angles[indices].astype(np.float32))

    def tick(self):
        if self.initialized or self.running or self.latest_scan is None:
            return
        now = time.monotonic()
        if now - self.last_search < self.search_interval:
            return
        with self.lock:
            snapshot = self.latest_scan
        self.last_search = now
        self.running = True
        try:
            result = self.search(snapshot)
            if result is None:
                return
            score, margin, x, y, yaw = result
            self.get_logger().info(
                'global scan candidate score=%.3f margin=%.3f pose=(%.2f, %.2f, %.1f deg)' %
                (score, margin, x, y, math.degrees(yaw)))
            if score < self.min_score or margin < self.min_margin:
                self.get_logger().warn('global scan candidate rejected: confidence is insufficient')
                return
            message = PoseWithCovarianceStamped()
            message.header.stamp = self.get_clock().now().to_msg()
            message.header.frame_id = self.map_frame
            message.pose.pose.position.x = x
            message.pose.pose.position.y = y
            message.pose.pose.position.z = 0.0
            qx, qy, qz, qw = _yaw_quaternion(yaw)
            message.pose.pose.orientation.x = qx
            message.pose.pose.orientation.y = qy
            message.pose.pose.orientation.z = qz
            message.pose.pose.orientation.w = qw
            message.pose.covariance[0] = 0.04
            message.pose.covariance[7] = 0.04
            message.pose.covariance[35] = 0.03
            self.publisher.publish(message)
            # This is a high-confidence initial search prior, not yet an
            # RTAB-Map loop/proximity constraint. Keep the two states distinct
            # so navigation never labels the seed as an accepted RTAB-Map
            # correction.
            self.status_publisher.publish(String(data='seeded'))
            self.initialized = True
            self.get_logger().info('published one verified global scan pose to /initialpose')
        finally:
            self.running = False

    def _score(self, points_x, points_y, x, y, yaw):
        c, s = math.cos(yaw), math.sin(yaw)
        world_x = x + c * points_x - s * points_y
        world_y = y + s * points_x + c * points_y
        cols = np.rint((world_x - self.origin_x) / self.resolution).astype(np.int32)
        rows = np.rint((self.origin_y + (self.height - 1) * self.resolution - world_y) /
                       self.resolution).astype(np.int32)
        valid = ((cols >= 1) & (cols < self.width - 1) &
                 (rows >= 1) & (rows < self.height - 1))
        if int(valid.sum()) < 25:
            return -1.0
        rows, cols = rows[valid], cols[valid]
        hit = (self.occupancy[rows, cols] |
               self.occupancy[rows - 1, cols] |
               self.occupancy[rows + 1, cols] |
               self.occupancy[rows, cols - 1] |
               self.occupancy[rows, cols + 1])
        return float(hit.mean() * valid.mean())

    @staticmethod
    def _distinct(candidate, selected):
        _, x, y, yaw = candidate
        for _, sx, sy, syaw in selected:
            distance = math.hypot(x - sx, y - sy)
            angle = abs(math.atan2(math.sin(yaw - syaw), math.cos(yaw - syaw)))
            if distance <= 0.5 and angle <= math.radians(30.0):
                return False
        return True

    def search(self, scan):
        ranges, angles = scan
        points_x = ranges * np.cos(angles)
        points_y = ranges * np.sin(angles)
        coarse = []
        xy_step = float(self.get_parameter('coarse_xy_step').value)
        yaw_step = math.radians(float(self.get_parameter('coarse_yaw_step_deg').value))
        for yaw in np.arange(-math.pi, math.pi, yaw_step):
            for x in np.arange(self.origin_x, self.origin_x + self.width * self.resolution, xy_step):
                for y in np.arange(self.origin_y, self.origin_y + self.height * self.resolution, xy_step):
                    coarse.append((self._score(points_x, points_y, x, y, yaw), x, y, yaw))
        # Keep the complete ranking for confidence evaluation. Truncating it
        # before non-maximum suppression can hide a distinct, nearly equal
        # global hypothesis and incorrectly report a perfect confidence gap.
        coarse.sort(reverse=True)
        seeds = []
        for candidate in coarse:
            if self._distinct(candidate, seeds):
                seeds.append(candidate)
            if len(seeds) == int(self.get_parameter('max_coarse_seeds').value):
                break
        fine = []
        radius = float(self.get_parameter('fine_xy_radius').value)
        step = float(self.get_parameter('fine_xy_step').value)
        yaw_radius = math.radians(float(self.get_parameter('fine_yaw_radius_deg').value))
        yaw_step = math.radians(float(self.get_parameter('fine_yaw_step_deg').value))
        for _, x0, y0, yaw0 in seeds:
            for yaw in np.arange(yaw0 - yaw_radius, yaw0 + yaw_radius + yaw_step * 0.5, yaw_step):
                for x in np.arange(x0 - radius, x0 + radius + step * 0.5, step):
                    for y in np.arange(y0 - radius, y0 + radius + step * 0.5, step):
                        fine.append((self._score(points_x, points_y, x, y, yaw), x, y, yaw))
        if not fine:
            return None
        fine.sort(reverse=True)
        best = fine[0]
        second = next((candidate for candidate in fine[1:] if self._distinct(candidate, [best])), None)
        margin = best[0] - second[0] if second is not None else best[0]
        return best[0], margin, best[1], best[2], best[3]


def main():
    rclpy.init()
    node = GlobalScanLocalizer()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
