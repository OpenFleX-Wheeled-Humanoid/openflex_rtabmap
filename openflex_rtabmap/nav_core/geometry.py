"""Bindings to the exact same filled-rectangle/polygon kernels used by C++ planners."""
import ctypes
from pathlib import Path
import numpy as np
from ament_index_python.packages import get_package_prefix

_library = None


def rectangle_samples(width, height, resolution, origin_x, origin_y, pose, half_x, half_y):
    """Return (flat cell indices, overlap depths), or None for an invalid/outside pose."""
    global _library
    geometry = np.asarray(
        [width, height, resolution, origin_x, origin_y, *pose, half_x, half_y],
        dtype=np.float64)
    if geometry.size != 10 or not np.isfinite(geometry).all() or resolution <= 0:
        return None
    _load_library()
    # A rotation cannot exceed the footprint diagonal in either world axis.
    side = int(np.ceil(2 * np.hypot(half_x, half_y) / resolution)) + 4
    capacity = min(int(width) * int(height), side * side)
    if capacity <= 0:
        return None
    indices = np.empty(capacity, dtype=np.int64)
    depths = np.empty(capacity, dtype=np.float64)
    count = _library.openflex_rectangle_samples(
        geometry.ctypes.data_as(ctypes.POINTER(ctypes.c_double)),
        indices.ctypes.data_as(ctypes.POINTER(ctypes.c_int64)),
        depths.ctypes.data_as(ctypes.POINTER(ctypes.c_double)), capacity)
    if count == -2:
        raise RuntimeError('shared rectangle sample capacity exceeded')
    return None if count < 0 else (indices[:count], depths[:count])


def polygon_samples(width, height, resolution, origin_x, origin_y, pose, vertices):
    """Return (flat cell indices, overlap depths) under a robot-frame polygon, or None."""
    geometry = np.asarray(
        [width, height, resolution, origin_x, origin_y, *pose], dtype=np.float64)
    outline = np.ascontiguousarray(vertices, dtype=np.float64)
    if (geometry.size != 8 or not np.isfinite(geometry).all() or resolution <= 0 or
            outline.ndim != 2 or outline.shape[1] != 2 or len(outline) < 3):
        return None
    _load_library()
    radius = float(np.max(np.hypot(outline[:, 0], outline[:, 1])))
    side = int(np.ceil(2 * radius / resolution)) + 4
    capacity = min(int(width) * int(height), side * side)
    if capacity <= 0:
        return None
    indices = np.empty(capacity, dtype=np.int64)
    depths = np.empty(capacity, dtype=np.float64)
    count = _library.openflex_polygon_samples(
        geometry.ctypes.data_as(ctypes.POINTER(ctypes.c_double)),
        outline.ctypes.data_as(ctypes.POINTER(ctypes.c_double)), len(outline),
        indices.ctypes.data_as(ctypes.POINTER(ctypes.c_int64)),
        depths.ctypes.data_as(ctypes.POINTER(ctypes.c_double)), capacity)
    if count == -2:
        raise RuntimeError('shared polygon sample capacity exceeded')
    return None if count < 0 else (indices[:count], depths[:count])


def _load_library():
    global _library
    if _library is None:
        path = Path(get_package_prefix('openflex_rtabmap')) / 'lib' / 'libopenflex_nav_geometry.so'
        _library = ctypes.CDLL(str(path))
        _library.openflex_rectangle_samples.argtypes = [
            ctypes.POINTER(ctypes.c_double), ctypes.POINTER(ctypes.c_int64),
            ctypes.POINTER(ctypes.c_double), ctypes.c_size_t]
        _library.openflex_rectangle_samples.restype = ctypes.c_int
        _library.openflex_polygon_samples.argtypes = [
            ctypes.POINTER(ctypes.c_double), ctypes.POINTER(ctypes.c_double), ctypes.c_size_t,
            ctypes.POINTER(ctypes.c_int64), ctypes.POINTER(ctypes.c_double), ctypes.c_size_t]
        _library.openflex_polygon_samples.restype = ctypes.c_int
        _library.openflex_motion_step.argtypes = [
            ctypes.POINTER(ctypes.c_double), ctypes.POINTER(ctypes.c_double),
            ctypes.POINTER(ctypes.c_double), ctypes.c_double,
            ctypes.POINTER(ctypes.c_double)]
        _library.openflex_motion_step.restype = None
    return _library


def motion_step(previous, target, acceleration, braking, dt):
    vector = ctypes.c_double * 3
    limits = (ctypes.c_double * 6)(*acceleration, *braking)
    output = vector()
    _load_library().openflex_motion_step(
        vector(*previous), vector(*target), limits, dt, output)
    return tuple(output)
