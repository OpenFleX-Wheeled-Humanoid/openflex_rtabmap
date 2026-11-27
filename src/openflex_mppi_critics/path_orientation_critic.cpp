// Copyright 2026 OpenFlex contributors
// Licensed under the Apache License, Version 2.0.
//
// Nav2 Humble's PathAngleCritic always asks the robot to face the path point
// it is heading for. On the planner's rotation-free translations (a sideways
// shift out of a tight spot) that turns the chassis into the obstacle it is
// avoiding. This critic scores the heading the planner wrote on the path pose
// instead, like PathAngleCritic's "consider path orientations" mode in later
// Nav2 releases. Outside planned shifts the planner keeps those headings
// within 30 deg of the path direction, so forward tracking is unchanged; and
// there is no forward/sideways mode that could flip between control cycles.

#include <algorithm>
#include <cmath>

#include "angles/angles.h"
#include "nav2_mppi_controller/critics/path_angle_critic.hpp"
#include "nav2_mppi_controller/tools/utils.hpp"
#include "pluginlib/class_list_macros.hpp"

namespace mppi::critics
{
class PathOrientationCritic : public PathAngleCritic
{
public:
  void score(CriticData & data) override
  {
    using xt::evaluation_strategy::immediate;
    if (!enabled_ || data.path.x.shape(0) == 0 ||
      utils::withinPositionGoalTolerance(threshold_to_consider_, data.state.pose.pose, data.path))
    {
      return;
    }
    utils::setPathFurthestPointIfNotSet(data);
    const size_t index = std::min(
      *data.furthest_reached_path_point + offset_from_furthest_, data.path.x.shape(0) - 1);
    const float path_yaw = static_cast<float>(data.path.yaws(index));
    const double pose_yaw = tf2::getYaw(data.state.pose.pose.orientation);
    constexpr double kAngularTolerance = 1e-6;
    if (std::abs(angles::shortest_angular_distance(pose_yaw, path_yaw)) <=
      max_angle_to_furthest_ + kAngularTolerance)
    {
      return;
    }
    auto yaws = xt::abs(utils::shortest_angular_distance(data.trajectories.yaws, path_yaw));
    data.costs += xt::pow(xt::mean(yaws, {1}, immediate) * weight_, power_);
  }
};
}  // namespace mppi::critics

PLUGINLIB_EXPORT_CLASS(mppi::critics::PathOrientationCritic, mppi::critics::CriticFunction)
