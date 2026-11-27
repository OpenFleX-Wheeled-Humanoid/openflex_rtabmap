// Shared filled-rectangle/cell-square geometry for planning, MPPI and safety.
#pragma once
#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include "openflex_nav_core/lethal_grid_index.hpp"

namespace openflex_nav_core
{
struct RectangleCells
{
  int width, height;
  double resolution, origin_x, origin_y, x, y, yaw, half_x, half_y;
  double c{0}, s{0}, radius_x{0}, radius_y{0}, cell_radius{0};
  int left{0}, bottom{0}, right{-1}, top{-1};

  bool prepare()
  {
    if (width <= 0 || height <= 0 || !std::isfinite(resolution) || resolution <= 0 ||
      !std::isfinite(origin_x) || !std::isfinite(origin_y) || !std::isfinite(x) ||
      !std::isfinite(y) || !std::isfinite(yaw) || !std::isfinite(half_x) ||
      !std::isfinite(half_y) || half_x <= 0 || half_y <= 0) {return false;}
    c = std::cos(yaw); s = std::sin(yaw);
    radius_x = half_x * std::abs(c) + half_y * std::abs(s);
    radius_y = half_x * std::abs(s) + half_y * std::abs(c);
    cell_radius = resolution * 0.5 * (std::abs(c) + std::abs(s));
    // Include every cell square touching the rectangle, not just cell centers.
    const double lx = std::ceil((x - radius_x - origin_x) / resolution - 1.0 - 1e-9);
    const double rx = std::floor((x + radius_x - origin_x) / resolution + 1e-9);
    const double by = std::ceil((y - radius_y - origin_y) / resolution - 1.0 - 1e-9);
    const double ty = std::floor((y + radius_y - origin_y) / resolution + 1e-9);
    if (lx < 0 || by < 0 || rx >= width || ty >= height) {return false;}
    left = static_cast<int>(lx); right = static_cast<int>(rx);
    bottom = static_cast<int>(by); top = static_cast<int>(ty);
    return true;
  }

  // Separating-axis test on the two rectangle axes and the two world axes.
  double depth(unsigned int cx, unsigned int cy) const
  {
    const double dx = origin_x + (cx + 0.5) * resolution - x;
    const double dy = origin_y + (cy + 0.5) * resolution - y;
    return std::min({
      half_x + cell_radius - std::abs(c * dx + s * dy),
      half_y + cell_radius - std::abs(-s * dx + c * dy),
      radius_x + resolution * 0.5 - std::abs(dx),
      radius_y + resolution * 0.5 - std::abs(dy)});
  }
  // A zero-area tangent to the padded boundary is not penetration. The
  // configured 3cm physical clearance remains intact; avoid raster edge chatter.
  bool intersects(unsigned int cx, unsigned int cy) const {return depth(cx, cy) > 1e-9;}

  template<class Visit> void visit(Visit && visitor) const
  {
    for (int cy = bottom; cy <= top; ++cy) {
      for (int cx = left; cx <= right; ++cx) {
        const double d = depth(cx, cy);
        if (d > 1e-9) {visitor(cx, cy, d);}
      }
    }
  }
};

inline bool rectangleBlocked(
  RectangleCells rectangle, const LethalGridIndex & index, const uint8_t * cells,
  bool allow_unknown = false, size_t * visited = nullptr)
{
  if (!cells || !rectangle.prepare()) {return true;}
  if (!index.possiblyBlocked(rectangle.left, rectangle.bottom, rectangle.right, rectangle.top)) {
    return false;
  }
  return index.anyLethal(
    rectangle.left, rectangle.bottom, rectangle.right, rectangle.top,
    [&](unsigned int x, unsigned int y) {
      return !(allow_unknown && cells[y * rectangle.width + x] == 255) &&
             rectangle.intersects(x, y);
    }, visited);
}
}  // namespace openflex_nav_core
