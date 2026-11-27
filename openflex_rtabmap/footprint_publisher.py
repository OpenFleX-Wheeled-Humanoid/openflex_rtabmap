"""Publish the OpenFlex chassis footprint for Collision Monitor and RViz."""

import ast

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy._rclpy_pybind11 import RCLError
from geometry_msgs.msg import Point, Point32, PolygonStamped
from rclpy.node import Node
from visualization_msgs.msg import Marker, MarkerArray


def rectangle(length, width, padding=0.0):
    half_length = max(0.0, float(length)) * 0.5 + padding
    half_width = max(0.0, float(width)) * 0.5 + padding
    return [(half_length, half_width), (half_length, -half_width),
            (-half_length, -half_width), (-half_length, half_width)]


def outline(text, fallback):
    """A Nav2 '[[x, y], ...]' polygon, or the fallback when the text is empty."""
    if not str(text).strip():
        return fallback
    return [(float(x), float(y)) for x, y in ast.literal_eval(str(text))]


class FootprintPublisher(Node):
    def __init__(self):
        super().__init__('rtabmap_footprint_publisher')
        self.declare_parameter('frame_id', 'base_link')
        # The real chassis outline and the collision outline (body grown by its
        # margin), both from config/robot/robot_footprint.yaml. Empty falls back to the
        # legacy rectangle of footprint_length x footprint_width (+ padding).
        self.declare_parameter('body_footprint', '')
        self.declare_parameter('collision_footprint', '')
        self.declare_parameter('footprint_length', 0.74)
        self.declare_parameter('footprint_width', 0.66)
        self.declare_parameter('footprint_padding', 0.03)
        self.declare_parameter('planner_marker_topic', '/rtabmap/planner_footprint')
        self.publisher = self.create_publisher(PolygonStamped, '/rtabmap/footprint', 2)
        self.marker_publisher = self.create_publisher(
            MarkerArray, self.get_parameter('planner_marker_topic').value, 2)
        self.create_timer(0.5, self.publish)

    def _outlines(self):
        length = self.get_parameter('footprint_length').value
        width = self.get_parameter('footprint_width').value
        padding = max(0.0, float(self.get_parameter('footprint_padding').value))
        body = outline(self.get_parameter('body_footprint').value, rectangle(length, width))
        collision = outline(self.get_parameter('collision_footprint').value,
                            rectangle(length, width, padding))
        return body, collision

    def _outline_marker(self, marker_id, points, color):
        marker = Marker()
        marker.header.frame_id = self.get_parameter('frame_id').value
        marker.header.stamp = self.get_clock().now().to_msg()
        marker.ns = 'openflex_planner_footprint'
        marker.id = marker_id
        marker.type = Marker.LINE_STRIP
        marker.action = Marker.ADD
        # The outline is expressed in base_link and must follow the robot
        # with the newest TF.  Without frame_locked RViz can reject a marker
        # when a delayed map->base_link transform is unavailable at the exact
        # publication timestamp.
        marker.frame_locked = True
        marker.pose.orientation.w = 1.0
        marker.scale.x = 0.025
        marker.color.r, marker.color.g, marker.color.b, marker.color.a = color
        for x, y in list(points) + [points[0]]:
            # visualization_msgs/Marker.points is geometry_msgs/Point[], not
            # Point32[].  A Point32 here aborts the node in rclpy during the
            # first publish, leaving RViz with no planner footprint topic.
            marker.points.append(Point(x=x, y=y, z=0.0))
        return marker

    def publish(self):
        body, collision = self._outlines()
        message = PolygonStamped()
        message.header.stamp = self.get_clock().now().to_msg()
        message.header.frame_id = self.get_parameter('frame_id').value
        for x, y in collision:
            message.polygon.points.append(Point32(x=x, y=y, z=0.0))
        self.publisher.publish(message)

        markers = MarkerArray()
        # Green is the real chassis outline.
        markers.markers.append(self._outline_marker(0, body, (0.1, 1.0, 0.2, 0.95)))
        # Yellow is the collision outline every planner, controller and guard check
        # uses: the body grown by its margin along its shape. Inflation is a cost
        # field around obstacle cells, not another outline, so it is not drawn here.
        markers.markers.append(self._outline_marker(1, collision, (1.0, 0.85, 0.05, 0.95)))
        self.marker_publisher.publish(markers)


def main():
    rclpy.init()
    node = FootprintPublisher()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException, RCLError):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
