// Copyright 2026 OpenFlex contributors
// Licensed under the Apache License, Version 2.0.
//
// Car-like cruising for the four-wheel-steer chassis.
//
// MPPI can correct a lateral path offset either by crabbing (vy) or by
// turning (wz). Path critics score both about equally, so the optimum flips
// between them from cycle to cycle; every flip re-steers all four wheels.
// This critic penalises the crab angle of each rollout,
//   sin^2(crab) = vy^2 / (vx^2 + vy^2 + speed_floor^2),
// which is independent of the cruise speed (the wheel angle a crab command
// produces depends on vy / vx, not on vy alone). Lateral motion stays fully
// available within near_goal_distance of the path end, and obstacle critics
// still outweigh this soft cost when a sideways move is the only safe option.

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>

#include "nav2_mppi_controller/critic_function.hpp"
#include "pluginlib/class_list_macros.hpp"

namespace mppi::critics
{
class LateralMotionCritic : public CriticFunction
{
public:
  void initialize() override
  {
    auto get = parameters_handler_->getParamGetter(name_);
    get(weight_, "cost_weight", 20.0);
    get(near_goal_distance_, "near_goal_distance", 0.50);
    get(speed_floor_, "speed_floor", 0.05);
    weight_ = std::max(0.0, weight_);
    near_goal_distance_ = std::max(0.0, near_goal_distance_);
    speed_floor_ = std::max(1e-3, speed_floor_);
    RCLCPP_INFO(logger_, "Lateral motion critic: baseline weight %.1f", weight_);
  }

  void score(CriticData & data) override
  {
    if (!enabled_ || weight_ <= 0.0 || data.path.x.size() == 0) {
      return;
    }

    const size_t goal_index = data.path.x.size() - 1;
    const double distance_to_goal = std::hypot(
      data.state.pose.pose.position.x - data.path.x(goal_index),
      data.state.pose.pose.position.y - data.path.y(goal_index));
    if (distance_to_goal <= near_goal_distance_) {
      return;
    }

    const auto & vx = data.state.vx;
    const auto & vy = data.state.vy;
    const size_t samples = std::min(data.costs.size(), vy.shape()[0]);
    const size_t steps = std::min(vx.shape()[1], vy.shape()[1]);
    if (samples == 0 || steps == 0) {
      return;
    }
    const double floor_squared = speed_floor_ * speed_floor_;
    for (size_t sample = 0; sample < samples; ++sample) {
      double crab = 0.0;
      for (size_t step = 0; step < steps; ++step) {
        const double lateral = vy(sample, step);
        const double forward = vx(sample, step);
        const double lateral_squared = lateral * lateral;
        crab += lateral_squared / (forward * forward + lateral_squared + floor_squared);
      }
      data.costs(sample) += static_cast<float>(
        weight_ * crab / static_cast<double>(steps));
    }
  }

protected:
  double weight_{20.0};
  double near_goal_distance_{0.50};
  double speed_floor_{0.05};
};
}  // namespace mppi::critics

PLUGINLIB_EXPORT_CLASS(mppi::critics::LateralMotionCritic, mppi::critics::CriticFunction)
