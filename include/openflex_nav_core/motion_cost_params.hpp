// Copyright 2026 OpenFlex contributors
// Licensed under the Apache License, Version 2.0.
//
// Both planner_server and controller_server read the same motion_cost.* values
// from one shared parameter file, so there is a single place to tune them.

#ifndef OPENFLEX_NAV_CORE__MOTION_COST_PARAMS_HPP_
#define OPENFLEX_NAV_CORE__MOTION_COST_PARAMS_HPP_

#include <string>

#include "openflex_nav_core/motion_cost.hpp"

namespace openflex_nav_core
{

template<typename NodeT>
double loadMotionParam(const NodeT & node, const std::string & key, double fallback)
{
  const std::string name = "motion_cost." + key;
  if (!node->has_parameter(name)) {
    node->template declare_parameter<double>(name, fallback);
  }
  return node->get_parameter(name).as_double();
}

template<typename NodeT>
MotionCostParams loadMotionCostParams(const NodeT & node)
{
  const double to_rad = kPi / 180.0;
  MotionCostParams p;
  p.cruise_speed = loadMotionParam(node, "cruise_speed", p.cruise_speed);
  p.edge_speed = loadMotionParam(node, "edge_speed", p.edge_speed);
  p.blind_speed = loadMotionParam(node, "blind_speed", p.blind_speed);
  p.clear_angle = to_rad * loadMotionParam(node, "clear_angle_deg", p.clear_angle / to_rad);
  p.visible_angle = to_rad * loadMotionParam(node, "visible_angle_deg", p.visible_angle / to_rad);
  p.yaw_rate = loadMotionParam(node, "yaw_rate", p.yaw_rate);
  p.realign_rate = loadMotionParam(node, "realign_rate", p.realign_rate);
  p.clearance_weight = loadMotionParam(node, "clearance_weight", p.clearance_weight);
  p.direction_preference = loadMotionParam(node, "direction_preference", p.direction_preference);
  p.blind_penalty = loadMotionParam(node, "blind_penalty", p.blind_penalty);
  p.min_direction_move = loadMotionParam(node, "min_direction_move", p.min_direction_move);
  return p;
}

}  // namespace openflex_nav_core

#endif  // OPENFLEX_NAV_CORE__MOTION_COST_PARAMS_HPP_
