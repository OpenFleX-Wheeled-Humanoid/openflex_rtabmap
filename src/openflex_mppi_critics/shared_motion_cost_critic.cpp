// Copyright 2026 OpenFlex contributors
// Licensed under the Apache License, Version 2.0.
//
// Scores rollouts with the motion cost the global planner searched with, so the
// two never disagree about sliding, turning, clearance or the perception sector.
// A rollout pays the seconds its motion takes above driving the same distance
// straight at cruise speed. The planner's heading is only a reference: it costs
// nothing until the rollout ends more than heading_tolerance away from it.
//
// motion_mode heading_forward (the planner then faces its route along its travel)
// adds a crab charge on every rollout step, sin^2(crab) = vy^2 / (vx^2 + vy^2 + floor^2),
// so the chassis faces the way it drives, and holds the end heading to a tighter
// tolerance. Both are released near the goal, where the final correction may slide.

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <stdexcept>
#include <string>
#include <vector>

#include "nav2_mppi_controller/critic_function.hpp"
#include "nav2_mppi_controller/tools/utils.hpp"
#include "openflex_mppi_critics/parallel_for.hpp"
#include "openflex_nav_core/motion_cost.hpp"
#include "openflex_nav_core/motion_cost_params.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "tf2/utils.h"

namespace mppi::critics
{
class SharedMotionCostCritic : public CriticFunction
{
public:
  void initialize() override
  {
    auto get = parameters_handler_->getParamGetter(name_);
    get(weight_, "cost_weight", 3.0);
    get(heading_weight_, "heading_weight", 3.0);
    get(heading_tolerance_, "heading_tolerance", 0.52);
    get(offset_from_furthest_, "offset_from_furthest", 6);
    get(release_distance_, "release_distance", 0.35);
    get(clearance_stride_, "clearance_stride", 4);
    get(num_threads_, "num_threads", 4);
    clearance_stride_ = std::max(1, clearance_stride_);
    pool_.resize(static_cast<size_t>(std::max(1, num_threads_)));
    motion_ = openflex_nav_core::loadMotionCostParams(parent_.lock());
    // Rollouts carry sampling noise that is never executed: the command is their weighted
    // mean. Measured every centimetre, that noise reads as constant re-steering, which grows
    // with distance and makes standing still the cheapest choice. Measure the direction
    // over a longer stretch; SwerveFeasibilityCritic scores the step-to-step wheel motion.
    get(motion_.min_direction_move, "direction_sample_distance", 0.10);
    // The route already chose the general direction, and the planner's heading steers the
    // chassis. Charging it here too only makes rollouts creep forward off a sideways route.
    get(motion_.direction_preference, "direction_preference", 0.0);
    // The last correction onto a goal is short and slow whichever way it points, and its
    // pull is weak: speed and sector charges would stop the robot just short of the goal.
    near_goal_motion_ = motion_;
    near_goal_motion_.clear_angle = openflex_nav_core::kPi;
    near_goal_motion_.visible_angle = openflex_nav_core::kPi;
    std::string mode;
    get(mode, "motion_mode", std::string("omni"), ParameterType::Static);
    if (!openflex_nav_core::parseMotionMode(mode, mode_)) {
      throw std::runtime_error(
              name_ + ".motion_mode must be omni or heading_forward, not '" + mode + "'");
    }
    get(forward_heading_weight_, "forward_heading_weight", 10.0);
    get(forward_heading_tolerance_, "forward_heading_tolerance", 0.10);
    get(forward_crab_weight_, "forward_crab_weight", 10.0);
    get(forward_crab_speed_floor_, "forward_crab_speed_floor", 0.05);
    forward_crab_speed_floor_ = std::max(1e-3, forward_crab_speed_floor_);
    RCLCPP_INFO(
      logger_, "Shared motion cost critic: weight %.1f, visible sector +-%.0f deg, motion mode %s",
      weight_, motion_.visible_angle * 180.0 / openflex_nav_core::kPi,
      openflex_nav_core::motionModeName(mode_));
  }

  void score(CriticData & data) override
  {
    if (!enabled_ || weight_ <= 0.0) {
      return;
    }
    const auto & xs = data.trajectories.x;
    const auto & ys = data.trajectories.y;
    const auto & yaws = data.trajectories.yaws;
    const size_t samples = std::min(data.costs.size(), xs.shape()[0]);
    const size_t steps = xs.shape()[1];
    if (samples == 0 || steps == 0) {
      return;
    }

    std::vector<openflex_nav_core::FootprintSample> polygon;
    for (const auto & point : costmap_ros_->getRobotFootprint()) {
      polygon.push_back({point.x, point.y});
    }
    const auto outline = openflex_nav_core::clearanceSamples(polygon);

    const openflex_nav_core::Pose2 origin{
      data.state.pose.pose.position.x, data.state.pose.pose.position.y,
      tf2::getYaw(data.state.pose.pose.orientation)};
    const double vx = data.state.speed.linear.x;
    const double vy = data.state.speed.linear.y;
    const bool moving = std::hypot(vx, vy) > 0.03;
    const double direction = origin.yaw + std::atan2(vy, vx);

    bool has_reference = false;
    double reference = 0.0;
    const size_t path_size = data.path.x.size();
    const bool near_goal = path_size > 0 && std::hypot(
      origin.x - data.path.x(path_size - 1), origin.y - data.path.y(path_size - 1)) <= release_distance_;
    const auto & motion = near_goal ? near_goal_motion_ : motion_;
    const bool forward = mode_ == openflex_nav_core::MotionMode::kHeadingForward && !near_goal;
    const double heading_weight = forward ? forward_heading_weight_ : heading_weight_;
    const double heading_tolerance = forward ? forward_heading_tolerance_ : heading_tolerance_;
    const double crab_weight = forward ? forward_crab_weight_ : 0.0;
    const double floor_squared = forward_crab_speed_floor_ * forward_crab_speed_floor_;
    const auto & vxs = data.state.vx;
    const auto & vys = data.state.vy;
    const size_t velocity_steps = crab_weight > 0.0 ?
      std::min({steps, vxs.shape()[1], vys.shape()[1]}) : 0;
    if (heading_weight > 0.0 && path_size > 0 && !near_goal) {
      utils::setPathFurthestPointIfNotSet(data);
      size_t index = std::min(
        *data.furthest_reached_path_point + static_cast<size_t>(offset_from_furthest_), path_size - 1);
      if (forward) {
        // The route ends with a turn on the spot to the goal heading, which the shim does
        // after arrival. Until then hold the heading the route arrives with.
        const double goal_x = data.path.x(path_size - 1);
        const double goal_y = data.path.y(path_size - 1);
        while (index > 0 &&
          std::hypot(data.path.x(index - 1) - goal_x, data.path.y(index - 1) - goal_y) < 0.01)
        {
          --index;
        }
      }
      reference = data.path.yaws(index);
      has_reference = true;
    }

    const auto lookup = [this](double x, double y) -> double {
        unsigned int mx, my;
        if (!costmap_->worldToMap(x, y, mx, my)) {
          return 252.0;
        }
        return openflex_nav_core::cellClearanceCost(costmap_->getCost(mx, my));
      };

    pool_.run(samples, [&](size_t begin, size_t end, size_t) {
        for (size_t sample = begin; sample < end; ++sample) {
          openflex_nav_core::TrajectoryCost rollout(motion);
          if (moving) {
            rollout.startMoving(origin, direction);
          } else {
            rollout.start(origin);
          }
          openflex_nav_core::Pose2 last = origin;
          double clearance = 0.0;
          for (size_t step = 0; step < steps; ++step) {
            const openflex_nav_core::Pose2 pose{xs(sample, step), ys(sample, step), yaws(sample, step)};
            if (step % static_cast<size_t>(clearance_stride_) == 0) {
              clearance = openflex_nav_core::footprintClearanceCost(outline, pose, lookup);
            }
            rollout.add(pose, clearance);
            last = pose;
          }
          double total = weight_ * openflex_nav_core::overheadSeconds(rollout, motion);
          if (has_reference) {
            const double error = std::abs(openflex_nav_core::wrapAngle(last.yaw - reference));
            const double excess = std::max(0.0, error - heading_tolerance);
            total += heading_weight * excess * excess;
          }
          if (velocity_steps > 0) {
            double crab = 0.0;
            for (size_t step = 0; step < velocity_steps; ++step) {
              const double forward_speed = vxs(sample, step);
              const double lateral = vys(sample, step);
              crab += lateral * lateral /
                (forward_speed * forward_speed + lateral * lateral + floor_squared);
            }
            total += crab_weight * crab / static_cast<double>(velocity_steps);
          }
          data.costs(sample) += static_cast<float>(total);
        }
      });
  }

protected:
  openflex_nav_core::MotionMode mode_{openflex_nav_core::MotionMode::kOmni};
  double forward_heading_weight_{10.0};
  double forward_heading_tolerance_{0.10};
  double forward_crab_weight_{10.0};
  double forward_crab_speed_floor_{0.05};
  openflex_nav_core::MotionCostParams motion_;
  openflex_nav_core::MotionCostParams near_goal_motion_;
  openflex_mppi_critics::ParallelFor pool_;
  double weight_{3.0};
  double heading_weight_{3.0};
  double heading_tolerance_{0.52};
  double release_distance_{0.35};
  int offset_from_furthest_{6};
  int clearance_stride_{4};
  int num_threads_{4};
};
}  // namespace mppi::critics

PLUGINLIB_EXPORT_CLASS(mppi::critics::SharedMotionCostCritic, mppi::critics::CriticFunction)
