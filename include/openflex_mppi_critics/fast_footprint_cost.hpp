// Copyright 2026 OpenFlex contributors
// Licensed under the Apache License, Version 2.0.
//
// Allocation-free footprint perimeter cost, bit-for-bit identical to Nav2
// Humble's FootprintCollisionChecker::footprintCost(): same worldToMap
// truncation, same nav2_util::LineIterator cell walk, same early return on
// LETHAL_OBSTACLE and same closing edge. Nav2 takes the footprint vector by
// value, so every call heap-copies it; the MPPI critics make ~70,000 such
// calls per control cycle. This version reads the costmap's char array
// directly; callers must hold the costmap mutex (the MPPI controller does
// while scoring).
#ifndef OPENFLEX_MPPI_CRITICS__FAST_FOOTPRINT_COST_HPP_
#define OPENFLEX_MPPI_CRITICS__FAST_FOOTPRINT_COST_HPP_

#include <algorithm>
#include <cstddef>
#include <cstdlib>

namespace openflex_mppi_critics
{
constexpr unsigned char kLethalObstacle = 254;

struct CostGridView
{
  const unsigned char * cells{nullptr};
  unsigned int size_x{0};
  unsigned int size_y{0};
  double origin_x{0.0};
  double origin_y{0.0};
  double resolution{0.0};

  // Costmap2D::worldToMap, verbatim.
  bool worldToMap(double wx, double wy, unsigned int & mx, unsigned int & my) const
  {
    if (wx < origin_x || wy < origin_y) {
      return false;
    }
    mx = static_cast<unsigned int>((wx - origin_x) / resolution);
    my = static_cast<unsigned int>((wy - origin_y) / resolution);
    return mx < size_x && my < size_y;
  }

  unsigned char cost(unsigned int mx, unsigned int my) const
  {
    return cells[my * size_x + mx];
  }

  bool valid() const
  {
    return cells != nullptr && size_x > 0 && size_y > 0 && resolution > 0.0;
  }
};

// FootprintCollisionChecker::lineCost over nav2_util::LineIterator.
inline double fastLineCost(const CostGridView & grid, int x0, int x1, int y0, int y1)
{
  const int deltax = std::abs(x1 - x0);
  const int deltay = std::abs(y1 - y0);
  int xinc1 = x1 >= x0 ? 1 : -1, xinc2 = xinc1;
  int yinc1 = y1 >= y0 ? 1 : -1, yinc2 = yinc1;
  int den, num, numadd, numpixels;
  if (deltax >= deltay) {
    xinc1 = 0;
    yinc2 = 0;
    den = deltax;
    num = deltax / 2;
    numadd = deltay;
    numpixels = deltax;
  } else {
    xinc2 = 0;
    yinc1 = 0;
    den = deltay;
    num = deltay / 2;
    numadd = deltax;
    numpixels = deltay;
  }
  int x = x0, y = y0;
  unsigned char line_cost = 0;
  for (int pixel = 0; pixel <= numpixels; ++pixel) {
    const unsigned char point_cost =
      grid.cost(static_cast<unsigned int>(x), static_cast<unsigned int>(y));
    if (point_cost == kLethalObstacle) {
      return static_cast<double>(kLethalObstacle);
    }
    line_cost = std::max(line_cost, point_cost);
    num += numadd;
    if (num >= den) {
      num -= den;
      x += xinc1;
      y += yinc1;
    }
    x += xinc2;
    y += yinc2;
  }
  return static_cast<double>(line_cost);
}

// FootprintCollisionChecker::footprintCost for an already oriented polygon.
inline double fastFootprintCost(
  const CostGridView & grid, const double * xs, const double * ys, std::size_t count)
{
  if (count == 0) {
    return 0.0;
  }
  unsigned int x0, y0, x1 = 0, y1 = 0;
  if (!grid.worldToMap(xs[0], ys[0], x0, y0)) {
    return static_cast<double>(kLethalObstacle);
  }
  const unsigned int xstart = x0, ystart = y0;
  double footprint_cost = 0.0;
  for (std::size_t i = 0; i + 1 < count; ++i) {
    if (!grid.worldToMap(xs[i + 1], ys[i + 1], x1, y1)) {
      return static_cast<double>(kLethalObstacle);
    }
    footprint_cost = std::max(
      fastLineCost(
        grid, static_cast<int>(x0), static_cast<int>(x1),
        static_cast<int>(y0), static_cast<int>(y1)), footprint_cost);
    x0 = x1;
    y0 = y1;
    if (footprint_cost == static_cast<double>(kLethalObstacle)) {
      return footprint_cost;
    }
  }
  if (count == 1) {
    x1 = xstart;
    y1 = ystart;
  }
  return std::max(
    fastLineCost(
      grid, static_cast<int>(xstart), static_cast<int>(x1),
      static_cast<int>(ystart), static_cast<int>(y1)), footprint_cost);
}
}  // namespace openflex_mppi_critics

#endif  // OPENFLEX_MPPI_CRITICS__FAST_FOOTPRINT_COST_HPP_
