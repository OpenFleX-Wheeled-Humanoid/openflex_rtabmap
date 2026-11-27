// Copyright 2026 OpenFlex contributors
// Licensed under the Apache License, Version 2.0.
#ifndef OPENFLEX_MPPI_CRITICS__INSCRIBED_RADIUS_INFLATION_LAYER_HPP_
#define OPENFLEX_MPPI_CRITICS__INSCRIBED_RADIUS_INFLATION_LAYER_HPP_

#include <cmath>
#include <stdexcept>

#include "nav2_costmap_2d/inflation_layer.hpp"

namespace openflex_mppi_critics
{

class InscribedRadiusInflationLayer final : public nav2_costmap_2d::InflationLayer
{
protected:
  void onInitialize() override
  {
    InflationLayer::onInitialize();
    declareParameter("inscribed_cost_radius", rclcpp::ParameterValue(0.10));
    auto node = node_.lock();
    if (!node || !node->get_parameter(
        name_ + ".inscribed_cost_radius", inscribed_cost_radius_))
    {
      throw std::runtime_error("Failed to load inscribed_cost_radius for inflation layer");
    }
    applyInscribedCostRadius();
  }

  void onFootprintChanged() override
  {
    InflationLayer::onFootprintChanged();
    applyInscribedCostRadius();
  }

private:
  void applyInscribedCostRadius()
  {
    const double physical_radius = layered_costmap_->getInscribedRadius();
    if (!std::isfinite(inscribed_cost_radius_) || inscribed_cost_radius_ < 0.0 ||
      inscribed_cost_radius_ > physical_radius + 1e-6)
    {
      throw std::runtime_error(
              "inscribed_cost_radius must be nonnegative and no larger than the footprint radius");
    }

    std::lock_guard<mutex_t> lock(*getMutex());
    inscribed_radius_ = inscribed_cost_radius_;
    computeCaches();
    need_reinflation_ = true;
  }

  double inscribed_cost_radius_{0.10};
};

}  // namespace openflex_mppi_critics

#endif  // OPENFLEX_MPPI_CRITICS__INSCRIBED_RADIUS_INFLATION_LAYER_HPP_
