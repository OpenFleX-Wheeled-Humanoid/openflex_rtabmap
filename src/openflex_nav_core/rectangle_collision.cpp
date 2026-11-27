#include <cstdint>
#include "openflex_nav_core/polygon_collision.hpp"
#include "openflex_nav_core/rectangle_collision.hpp"

// Stable minimal C ABI; Python uses the same compiled geometry as C++ callers.
extern "C" int openflex_rectangle_samples(
  const double * g, int64_t * indices, double * depths, size_t capacity)
{
  if (!g || !indices || !depths || !std::isfinite(g[0]) || !std::isfinite(g[1]) ||
    g[0] < 1 || g[1] < 1 || g[0] > 1000000 || g[1] > 1000000) {return -1;}
  openflex_nav_core::RectangleCells r{
    static_cast<int>(g[0]), static_cast<int>(g[1]), g[2], g[3], g[4],
    g[5], g[6], g[7], g[8], g[9]};
  if (!r.prepare()) {return -1;}
  size_t n = 0;
  r.visit([&](unsigned int x, unsigned int y, double depth) {
    if (n < capacity) {indices[n] = static_cast<int64_t>(y) * r.width + x; depths[n] = depth;}
    ++n;
  });
  return n > capacity ? -2 : static_cast<int>(n);
}

// g = width, height, resolution, origin_x, origin_y, x, y, yaw; xy = robot-frame vertices.
extern "C" int openflex_polygon_samples(
  const double * g, const double * xy, size_t vertex_count,
  int64_t * indices, double * depths, size_t capacity)
{
  if (!g || !xy || !indices || !depths || !std::isfinite(g[0]) || !std::isfinite(g[1]) ||
    g[0] < 1 || g[1] < 1 || g[0] > 1000000 || g[1] > 1000000) {return -1;}
  openflex_nav_core::FootprintPolygon polygon;
  if (!polygon.assign(xy, vertex_count)) {return -1;}
  openflex_nav_core::PolygonCells cells{
    static_cast<int>(g[0]), static_cast<int>(g[1]), g[2], g[3], g[4], g[5], g[6], g[7],
    &polygon};
  if (!cells.prepare()) {return -1;}
  size_t n = 0;
  cells.visit([&](unsigned int x, unsigned int y, double depth) {
    if (n < capacity) {indices[n] = static_cast<int64_t>(y) * cells.width + x; depths[n] = depth;}
    ++n;
  });
  return n > capacity ? -2 : static_cast<int>(n);
}


#include "openflex_nav_core/motion_limits.hpp"
extern "C" void openflex_motion_step(const double * previous, const double * target, const double * limits, double dt, double * output)
{
  for (size_t i = 0; i < 3; ++i) {
    output[i] = openflex_nav_core::boundedVelocity(target[i], previous[i], limits[i], limits[i + 3], dt);
  }
}
