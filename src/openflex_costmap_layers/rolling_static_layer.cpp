// Copyright 2026 OpenFlex contributors
// Licensed under the Apache License, Version 2.0.
#include "openflex_costmap_layers/rolling_static_layer.hpp"

#include <algorithm>
#include <limits>
#include <mutex>
#include "pluginlib/class_list_macros.hpp"

namespace openflex_costmap_layers
{
void RollingStaticLayer::updateBounds(
  double robot_x, double robot_y, double robot_yaw,
  double * min_x, double * min_y, double * max_x, double * max_y)
{
  if (!layered_costmap_->isRolling()) {
    StaticLayer::updateBounds(robot_x, robot_y, robot_yaw, min_x, min_y, max_x, max_y);
    return;
  }

  // Costmap2D uses a recursive mutex; keep the inherited map lifecycle and our
  // readiness check together. The base consumes buffered maps, extra bounds and
  // footprint updates, but its map-frame bounds must not escape into odom.
  std::lock_guard<nav2_costmap_2d::Costmap2D::mutex_t> guard(*getMutex());
  double unused_min_x = std::numeric_limits<double>::max();
  double unused_min_y = unused_min_x;
  double unused_max_x = std::numeric_limits<double>::lowest();
  double unused_max_y = unused_max_x;
  StaticLayer::updateBounds(
    robot_x, robot_y, robot_yaw,
    &unused_min_x, &unused_min_y, &unused_max_x, &unused_max_y);
  if (!enabled_ || !map_received_in_update_bounds_) {
    return;
  }

  // LayeredCostmap has already snapped the rolling origin to its grid. Use
  // those actual bounds (not robot +/- half size) and include the last row and
  // column. Repainting also removes stale wall projections after a TF change.
  const auto * master = layered_costmap_->getCostmap();
  const double origin_x = master->getOriginX();
  const double origin_y = master->getOriginY();
  *min_x = std::min(*min_x, origin_x);
  *min_y = std::min(*min_y, origin_y);
  *max_x = std::max(
    *max_x, origin_x + master->getSizeInCellsX() * master->getResolution());
  *max_y = std::max(
    *max_y, origin_y + master->getSizeInCellsY() * master->getResolution());
}
}  // namespace openflex_costmap_layers

PLUGINLIB_EXPORT_CLASS(openflex_costmap_layers::RollingStaticLayer, nav2_costmap_2d::Layer)
