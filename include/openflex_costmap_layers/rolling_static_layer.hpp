// Copyright 2026 OpenFlex contributors
// Licensed under the Apache License, Version 2.0.
#ifndef OPENFLEX_COSTMAP_LAYERS__ROLLING_STATIC_LAYER_HPP_
#define OPENFLEX_COSTMAP_LAYERS__ROLLING_STATIC_LAYER_HPP_

#include "nav2_costmap_2d/static_layer.hpp"

namespace openflex_costmap_layers
{
// Keep the upstream subscription, map interpretation, TF sampling and cost merge.
// Only the rolling window's dirty-region calculation differs from Humble 1.1.20.
class RollingStaticLayer : public nav2_costmap_2d::StaticLayer
{
public:
  void updateBounds(
    double robot_x, double robot_y, double robot_yaw,
    double * min_x, double * min_y, double * max_x, double * max_y) override;
};
}  // namespace openflex_costmap_layers

#endif  // OPENFLEX_COSTMAP_LAYERS__ROLLING_STATIC_LAYER_HPP_
