// Shared filled-polygon/cell-square geometry for planning, MPPI and safety.
// The footprint may be any simple polygon around the robot origin, concave included,
// so the chassis outline is checked as drawn rather than as its bounding box.
#pragma once
#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <vector>
#include "openflex_nav_core/lethal_grid_index.hpp"

namespace openflex_nav_core
{
struct FootprintPolygon
{
  static constexpr size_t kMaxVertices = 128;
  std::vector<double> x, y;
  double radius{0.0};  // farthest vertex from the robot origin
  double inner{0.0};   // inscribed radius when the origin is inside, else 0

  template<class Points> bool assign(const Points & points)
  {
    x.clear(); y.clear();
    for (const auto & point : points) {
      x.push_back(static_cast<double>(point.x));
      y.push_back(static_cast<double>(point.y));
    }
    return finish();
  }

  bool assign(const double * xy, size_t count)
  {
    x.clear(); y.clear();
    for (size_t i = 0; xy && i < count; ++i) {x.push_back(xy[2 * i]); y.push_back(xy[2 * i + 1]);}
    return finish();
  }

  bool valid() const {return x.size() >= 3 && x.size() <= kMaxVertices && radius > 0.0;}

  // Smallest distance from the robot origin to the outline (its inscribed radius).
  double inscribed() const
  {
    double best = std::numeric_limits<double>::max();
    for (size_t i = 0, j = x.size() - 1; i < x.size(); j = i++) {
      const double ex = x[i] - x[j], ey = y[i] - y[j];
      const double length2 = ex * ex + ey * ey;
      const double t = length2 > 0.0 ?
        std::clamp(-(x[j] * ex + y[j] * ey) / length2, 0.0, 1.0) : 0.0;
      best = std::min(best, std::hypot(x[j] + t * ex, y[j] + t * ey));
    }
    return best;
  }

private:
  bool finish()
  {
    radius = 0.0;
    for (size_t i = 0; i < x.size(); ++i) {
      if (!std::isfinite(x[i]) || !std::isfinite(y[i])) {radius = 0.0; return false;}
      radius = std::max(radius, std::hypot(x[i], y[i]));
    }
    bool origin_inside = false;
    for (size_t i = 0, j = x.size() - 1; i < x.size(); j = i++) {
      if ((y[j] > 0.0) != (y[i] > 0.0) && 0.0 < x[j] - y[j] * (x[i] - x[j]) / (y[i] - y[j])) {
        origin_inside = !origin_inside;
      }
    }
    inner = valid() && origin_inside ? inscribed() : 0.0;
    return valid();
  }
};

struct PolygonCells
{
  int width, height;
  double resolution, origin_x, origin_y, x, y, yaw;
  const FootprintPolygon * polygon;
  std::array<double, FootprintPolygon::kMaxVertices> wx{}, wy{};
  size_t count{0};
  int left{0}, bottom{0}, right{-1}, top{-1};

  bool prepare()
  {
    if (!polygon || !polygon->valid() || width <= 0 || height <= 0 ||
      !std::isfinite(resolution) || resolution <= 0 || !std::isfinite(origin_x) ||
      !std::isfinite(origin_y) || !std::isfinite(x) || !std::isfinite(y) ||
      !std::isfinite(yaw)) {return false;}
    const double c = std::cos(yaw), s = std::sin(yaw);
    count = polygon->x.size();
    double min_x = x, max_x = x, min_y = y, max_y = y;
    for (size_t i = 0; i < count; ++i) {
      wx[i] = x + c * polygon->x[i] - s * polygon->y[i];
      wy[i] = y + s * polygon->x[i] + c * polygon->y[i];
      min_x = std::min(min_x, wx[i]); max_x = std::max(max_x, wx[i]);
      min_y = std::min(min_y, wy[i]); max_y = std::max(max_y, wy[i]);
    }
    // Include every cell square touching the outline's bounds, not just cell centers.
    const double lx = std::ceil((min_x - origin_x) / resolution - 1.0 - 1e-9);
    const double rx = std::floor((max_x - origin_x) / resolution + 1e-9);
    const double by = std::ceil((min_y - origin_y) / resolution - 1.0 - 1e-9);
    const double ty = std::floor((max_y - origin_y) / resolution + 1e-9);
    if (lx < 0 || by < 0 || rx >= width || ty >= height) {return false;}
    left = static_cast<int>(lx); right = static_cast<int>(rx);
    bottom = static_cast<int>(by); top = static_cast<int>(ty);
    return true;
  }

  // How far the cell square reaches into the polygon, along the outline's nearest
  // normal; zero when they share no area. A cell whose center is inside counts its
  // distance to the outline plus the square's reach, so moving away never deepens it.
  double depth(unsigned int cx, unsigned int cy) const
  {
    const double px = origin_x + (cx + 0.5) * resolution;
    const double py = origin_y + (cy + 0.5) * resolution;
    const double half = resolution * 0.5;
    bool inside = false, crosses = false;
    double best = std::numeric_limits<double>::max(), nx = 1.0, ny = 0.0;
    for (size_t i = 0, j = count - 1; i < count; j = i++) {
      const double ax = wx[j], ay = wy[j], bx = wx[i], by = wy[i];
      if ((ay > py) != (by > py) && px < ax + (py - ay) * (bx - ax) / (by - ay)) {
        inside = !inside;
      }
      const double ex = bx - ax, ey = by - ay, length2 = ex * ex + ey * ey;
      const double t = length2 > 0.0 ?
        std::clamp(((px - ax) * ex + (py - ay) * ey) / length2, 0.0, 1.0) : 0.0;
      const double dx = px - (ax + t * ex), dy = py - (ay + t * ey);
      const double distance2 = dx * dx + dy * dy;
      if (distance2 < best) {
        best = distance2;
        const double norm = std::sqrt(distance2 > 1e-18 ? distance2 : length2);
        if (norm > 0.0) {
          nx = distance2 > 1e-18 ? dx / norm : -ey / norm;
          ny = distance2 > 1e-18 ? dy / norm : ex / norm;
        }
      }
      // A zero-area tangent to a cell side is not penetration; avoid raster chatter.
      crosses = crosses || segmentCrossesSquare(ax, ay, bx, by, px, py, half - 1e-9);
    }
    const double reach = half * (std::abs(nx) + std::abs(ny));
    const double distance = std::sqrt(best);
    if (inside) {return distance + reach;}
    return crosses ? std::max(reach - distance, 1e-6) : 0.0;
  }
  bool intersects(unsigned int cx, unsigned int cy) const
  {
    // Whole cell beyond the circumscribed circle, or within the inscribed one.
    const double distance = std::hypot(
      origin_x + (cx + 0.5) * resolution - x, origin_y + (cy + 0.5) * resolution - y);
    const double half_diagonal = resolution * 0.70710678118654757;
    if (distance > polygon->radius + half_diagonal) {return false;}
    if (distance + half_diagonal < polygon->inner) {return true;}
    return depth(cx, cy) > 1e-9;
  }

  template<class Visit> void visit(Visit && visitor) const
  {
    for (int cy = bottom; cy <= top; ++cy) {
      for (int cx = left; cx <= right; ++cx) {
        const double d = depth(cx, cy);
        if (d > 1e-9) {visitor(cx, cy, d);}
      }
    }
  }

private:
  // Liang-Barsky clip of segment a-b against the open square around (px, py).
  static bool segmentCrossesSquare(
    double ax, double ay, double bx, double by, double px, double py, double half)
  {
    const double dx = bx - ax, dy = by - ay;
    const double p[4] = {-dx, dx, -dy, dy};
    const double q[4] = {ax - (px - half), (px + half) - ax, ay - (py - half), (py + half) - ay};
    double t0 = 0.0, t1 = 1.0;
    for (int k = 0; k < 4; ++k) {
      if (p[k] == 0.0) {
        if (q[k] <= 0.0) {return false;}
        continue;
      }
      const double r = q[k] / p[k];
      if (p[k] < 0.0) {
        if (r > t1) {return false;}
        t0 = std::max(t0, r);
      } else {
        if (r < t0) {return false;}
        t1 = std::min(t1, r);
      }
    }
    return t0 < t1;
  }
};

inline bool polygonBlocked(
  PolygonCells footprint, const LethalGridIndex & index, const uint8_t * cells,
  bool allow_unknown = false, size_t * visited = nullptr)
{
  if (!cells || !footprint.prepare()) {return true;}
  if (!index.possiblyBlocked(footprint.left, footprint.bottom, footprint.right, footprint.top)) {
    return false;
  }
  return index.anyLethal(
    footprint.left, footprint.bottom, footprint.right, footprint.top,
    [&](unsigned int x, unsigned int y) {
      return !(allow_unknown && cells[y * footprint.width + x] == 255) &&
             footprint.intersects(x, y);
    }, visited);
}
}  // namespace openflex_nav_core
