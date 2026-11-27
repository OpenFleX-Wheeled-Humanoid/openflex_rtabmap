"""Fit the navigation footprints to the chassis meshes in swerve_description.

body:      the chassis silhouette seen from above (every visual mesh, with each wheel
           swept through its whole steering range), simplified so it never cuts into it.
collision: the body outline grown outward by the collision margin, following its shape.
slowdown:  the collision outline grown again, Collision Monitor's slowdown zone.

Writes config/robot/robot_footprint.yaml. Copy `collision` into both costmaps' `footprint` in
config/navigation/nav2_mppi.yaml; the launch contract refuses to start if the two differ.

    python3 tools/fit_robot_footprint.py [--margin 0.03] [--slowdown 0.04] [--write]
"""
import argparse
import math
import struct
import xml.etree.ElementTree as ET
from pathlib import Path

import cv2
import numpy as np
import xacro
from ament_index_python.packages import get_package_share_directory

PACKAGE = Path(__file__).resolve().parents[1]
RESOLUTION = 0.0005  # raster cell, metres
EXTENT = 0.60        # raster half size, metres
TOLERANCE = 0.002    # simplification may add at most this much (never removes)


def rpy_matrix(roll, pitch, yaw):
    cr, sr, cp, sp = math.cos(roll), math.sin(roll), math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    return np.array([
        [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
        [-sp, cp * sr, cp * cr]])


def transform(origin):
    def values(key):
        return [float(v) for v in (origin.get(key, '0 0 0') if origin is not None
                                   else '0 0 0').split()]
    matrix = np.eye(4)
    matrix[:3, :3] = rpy_matrix(*values('rpy'))
    matrix[:3, 3] = values('xyz')
    return matrix


def read_stl(path):
    data = path.read_bytes()
    count = struct.unpack('<I', data[80:84])[0]
    if 84 + 50 * count == len(data):
        record = np.dtype([('n', '<f4', 3), ('v', '<f4', (3, 3)), ('a', '<u2')])
        return np.frombuffer(data[84:], dtype=record, count=count)['v'].astype(float)
    vertices = [line.split()[1:4] for line in data.decode().splitlines()
                if line.strip().startswith('vertex')]
    return np.asarray(vertices, dtype=float).reshape(-1, 3, 3)


def chassis_triangles(urdf, steering_step_deg=5.0):
    """Every visual mesh triangle in base_link; steered links at all steering angles."""
    root = ET.fromstring(urdf)
    joints = {j.find('child').get('link'): j for j in root.findall('joint')}
    share = Path(get_package_share_directory('swerve_description'))

    def chain(link, steering):
        matrix = np.eye(4)
        while link in joints:
            joint = joints[link]
            local = transform(joint.find('origin'))
            if joint.get('type') == 'revolute':
                angle = steering
                lower = float(joint.find('limit').get('lower'))
                upper = float(joint.find('limit').get('upper'))
                angle = min(max(angle, lower), upper)
                axis = np.array([float(v) for v in joint.find('axis').get('xyz').split()])
                if not np.allclose(axis, (0, 0, 1)):
                    raise RuntimeError('only vertical steering axes are supported')
                rotation = np.eye(4)
                rotation[:3, :3] = rpy_matrix(0, 0, angle)
                local = local @ rotation
            matrix = local @ matrix
            link = joint.find('parent').get('link')
        return matrix

    def steered(link):
        while link in joints:
            if joints[link].get('type') == 'revolute':
                return True
            link = joints[link].find('parent').get('link')
        return False

    triangles = []
    for link in root.findall('link'):
        for visual in link.findall('visual'):
            mesh = visual.find('geometry/mesh')
            if mesh is None:
                continue
            name = mesh.get('filename').split('/')[-1]
            scale = np.array([float(v) for v in mesh.get('scale', '1 1 1').split()])
            local = read_stl(share / 'meshes' / name) * scale
            angles = (np.radians(np.arange(-90.0, 90.0 + 1e-9, steering_step_deg))
                      if steered(link.get('name')) else [0.0])
            for angle in angles:
                matrix = chain(link.get('name'), angle) @ transform(visual.find('origin'))
                world = local @ matrix[:3, :3].T + matrix[:3, 3]
                triangles.append(world[:, :, :2])
    return np.concatenate(triangles)


def to_pixels(xy):
    return np.rint((np.asarray(xy) + EXTENT) / RESOLUTION).astype(np.int32)


def to_metres(pixels):
    return np.asarray(pixels, dtype=float) * RESOLUTION - EXTENT


def raster_triangles(triangles):
    size = int(round(2 * EXTENT / RESOLUTION)) + 1
    mask = np.zeros((size, size), np.uint8)
    for triangle in to_pixels(triangles):
        cv2.fillConvexPoly(mask, triangle, 1)
    return mask


def raster_polygon(points):
    size = int(round(2 * EXTENT / RESOLUTION)) + 1
    mask = np.zeros((size, size), np.uint8)
    cv2.fillPoly(mask, [to_pixels(points)], 1)
    return mask


def grown_outline(mask, distance):
    """Outline of mask grown by distance, simplified without cutting into the growth."""
    outside = cv2.distanceTransform((1 - mask).astype(np.uint8), cv2.DIST_L2, 5)
    grown = (outside * RESOLUTION <= distance + TOLERANCE).astype(np.uint8)
    contours, _ = cv2.findContours(grown, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)
    contour = max(contours, key=cv2.contourArea)
    simplified = cv2.approxPolyDP(contour, TOLERANCE / RESOLUTION, True)[:, 0, :]
    points = to_metres(simplified)
    if np.sum(points[:, 0] * np.roll(points[:, 1], -1) -
              np.roll(points[:, 0], -1) * points[:, 1]) < 0:
        points = points[::-1]  # counter-clockwise
    return np.round(points, 3)


def boundary_distance(points, polygon):
    """Signed distance from points to the polygon boundary, positive inside."""
    a = polygon
    b = np.roll(polygon, -1, axis=0)
    edge = b - a
    rel = points[:, None, :] - a[None, :, :]
    t = np.clip((rel * edge).sum(-1) / (edge * edge).sum(-1), 0.0, 1.0)
    nearest = a[None] + t[..., None] * edge[None]
    distance = np.linalg.norm(points[:, None, :] - nearest, axis=-1).min(axis=1)
    path = polygon.astype(np.float32)
    sign = np.array([1.0 if cv2.pointPolygonTest(path, (float(x), float(y)), False) >= 0
                     else -1.0 for x, y in points])
    return sign * distance


def yaml_polygon(points):
    return '[' + ', '.join('[%.3f, %.3f]' % (x + 0.0, y + 0.0) for x, y in points) + ']'


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--margin', type=float, default=0.03)
    parser.add_argument('--slowdown', type=float, default=0.04)
    parser.add_argument('--write', action='store_true')
    options = parser.parse_args()

    description = Path(get_package_share_directory('swerve_description'))
    urdf = xacro.process_file(str(description / 'urdf' / 'swerve.urdf.xacro')).toxml()
    triangles = chassis_triangles(urdf)
    mesh = raster_triangles(triangles)
    body = grown_outline(mesh, 0.0)
    collision = grown_outline(raster_polygon(body), options.margin)
    slowdown = grown_outline(raster_polygon(collision), options.slowdown)

    vertices = triangles.reshape(-1, 2)
    to_body = boundary_distance(vertices[::7], body)
    to_collision = boundary_distance(vertices[::7], collision)
    print('mesh triangles %d, body %d vertices, collision %d vertices' %
          (len(triangles), len(body), len(collision)))
    print('mesh inside body: deepest outside %.4f m' % max(0.0, -to_body.min()))
    print('mesh to collision boundary: at least %.4f m' % to_collision.min())
    print('body x[%.3f, %.3f] y[%.3f, %.3f]' % (
        body[:, 0].min(), body[:, 0].max(), body[:, 1].min(), body[:, 1].max()))
    print('collision x[%.3f, %.3f] y[%.3f, %.3f]' % (
        collision[:, 0].min(), collision[:, 0].max(),
        collision[:, 1].min(), collision[:, 1].max()))
    print('body:', yaml_polygon(body))
    print('collision:', yaml_polygon(collision))
    print('slowdown: %d vertices' % len(slowdown))
    if options.write:
        target = PACKAGE / 'config' / 'robot' / 'robot_footprint.yaml'
        target.write_text(
            '# Generated by tools/fit_robot_footprint.py from the swerve_description meshes.\n'
            '# body: the real chassis outline (RViz green), wheels swept through steering.\n'
            '# collision: body grown %.0f cm along its shape (RViz yellow); every collision\n'
            '# check uses it, and it must equal both costmaps\' footprint in nav2_mppi.yaml.\n'
            '# slowdown: collision grown %.0f cm more, Collision Monitor\'s slowdown zone.\n'
            'robot_footprint:\n'
            '  collision_margin: %.3f\n'
            '  slowdown_margin: %.3f\n'
            "  body: '%s'\n"
            "  collision: '%s'\n"
            "  slowdown: '%s'\n" % (
                options.margin * 100, options.slowdown * 100, options.margin,
                options.slowdown, yaml_polygon(body), yaml_polygon(collision),
                yaml_polygon(slowdown)))
        print('wrote', target)


if __name__ == '__main__':
    main()
