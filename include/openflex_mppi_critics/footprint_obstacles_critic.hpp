// Copyright 2026 OpenFlex contributors
// Licensed under the Apache License, Version 2.0.
#ifndef OPENFLEX_MPPI_CRITICS__FOOTPRINT_OBSTACLES_CRITIC_HPP_
#define OPENFLEX_MPPI_CRITICS__FOOTPRINT_OBSTACLES_CRITIC_HPP_

#include <algorithm>
#include <cmath>
#include <chrono>
#include <limits>
#include <memory>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "diagnostic_msgs/msg/diagnostic_array.hpp"
#include "diagnostic_msgs/msg/diagnostic_status.hpp"
#include "diagnostic_msgs/msg/key_value.hpp"
#include "rclcpp_lifecycle/lifecycle_publisher.hpp"

#include "nav2_mppi_controller/critics/obstacles_critic.hpp"
#include "openflex_mppi_critics/fast_footprint_cost.hpp"
#include "openflex_nav_core/polygon_collision.hpp"
#include "openflex_mppi_critics/parallel_for.hpp"

namespace mppi::critics
{

// Keep Nav2's obstacle objective, but do not infer footprint clearance from
// center cost: the configured inflation radius can be smaller than the robot.
class FootprintObstaclesCritic : public ObstaclesCritic
{
public:
  void initialize() override
  {
    ObstaclesCritic::initialize();
    auto get = parameters_handler_->getParamGetter(name_);
    get(inflation_inscribed_radius_, "inflation_inscribed_radius", 0.10);
    get(cache_footprint_geometry_, "cache_footprint_geometry", true);
    // Trajectories are scored in parallel slices; 1 restores single-threaded scoring.
    get(num_threads_, "num_threads", 4);
    // Read legacy settings for compatibility; ordinary MPPI tracking never
    // masks existing collisions. The explicit recovery path owns that policy.
    get(start_escape_distance_, "start_escape_distance", 0.0);
    get(start_overlap_depth_, "start_overlap_depth", 0.07);
    pool_.resize(static_cast<size_t>(std::max(1, num_threads_)));
    if (!std::isfinite(inflation_inscribed_radius_) || inflation_inscribed_radius_ < 0.0F) {
      throw std::runtime_error("inflation_inscribed_radius must be finite and nonnegative");
    }
    if (auto node = parent_.lock()) {
      diagnostic_publisher_ = node->create_publisher<diagnostic_msgs::msg::DiagnosticArray>(
        "/rtabmap/mppi_footprint_critic", rclcpp::QoS(1));
      // Critics have no activate callback in Humble. Scoring itself only runs
      // while the controller is active, so activate this diagnostic publisher here.
      diagnostic_publisher_->on_activate();
    }
  }

  void score(CriticData & data) override
  {
    if (consider_footprint_) {
      circumscribed_radius_ = static_cast<float>(
        costmap_ros_->getLayeredCostmap()->getCircumscribedRadius());
      circumscribed_cost_ = -1.0F;
    }
    const float original_repulsion = repulsion_weight_;
    if (inflation_radius_ <= inflation_inscribed_radius_) {
      repulsion_weight_ = 0.0F;
    }
    try {
      scoreWithConfiguredInscribedRadius(data);
    } catch (...) {
      repulsion_weight_ = original_repulsion;
      throw;
    }
    repulsion_weight_ = original_repulsion;
  }

private:
  float distanceToConfiguredInflation(const CollisionCost & cost) const
  {
    const float scale = inflation_scale_factor_;
    float distance = (scale * inflation_inscribed_radius_ - std::log(cost.cost) +
      std::log(253.0F)) / scale;
    if (!cost.using_footprint) {
      distance -= inflation_inscribed_radius_;
    }
    return distance;
  }

  void scoreWithConfiguredInscribedRadius(CriticData & data)
  {
    using xt::evaluation_strategy::immediate;
    if (!enabled_) {
      return;
    }

    const auto score_start = std::chrono::steady_clock::now();
    const bool collect_diagnostics = shouldCollectDiagnostics(score_start);
    size_t sampled_pose_count = 0;
    size_t footprint_check_count = 0;
    size_t lethal_pose_count = 0;
    size_t inscribed_pose_count = 0;
    size_t colliding_trajectory_count = 0;
    float max_sampled_cost = 0.0F;

    if (consider_footprint_) {
      possibly_inscribed_cost_ = -1.0F;
      // The controller holds the map mutex during scoring. Cache geometry
      // once, rather than copying it for every one of the 70,000 poses.
      scoring_footprint_ = costmap_ros_->getRobotFootprint();
      oriented_footprint_.resize(scoring_footprint_.size());
      // Same map collision_checker_ reads (ObstaclesCritic binds it to costmap_).
      grid_.cells = costmap_->getCharMap();
      grid_.size_x = costmap_->getSizeInCellsX();
      grid_.size_y = costmap_->getSizeInCellsY();
      grid_.origin_x = costmap_->getOriginX();
      grid_.origin_y = costmap_->getOriginY();
      grid_.resolution = costmap_->getResolution();
      collision_index_.rebuild(grid_.cells, grid_.size_x, grid_.size_y);
      collision_outline_.assign(scoring_footprint_);
      start_collision_ = outlineBlocked(
        data.state.pose.pose.position.x, data.state.pose.pose.position.y,
        tf2::getYaw(data.state.pose.pose.orientation));
    } else {
      start_collision_ = false;
    }

    const bool near_goal = utils::withinPositionGoalTolerance(
      near_goal_distance_, data.state.pose.pose, data.path);
    auto raw_cost = xt::xtensor<float, 1>::from_shape({data.costs.shape(0)});
    raw_cost.fill(0.0F);
    auto repulsive_cost = xt::xtensor<float, 1>::from_shape({data.costs.shape(0)});
    repulsive_cost.fill(0.0F);

    const size_t traj_len = data.trajectories.x.shape(1);
    const size_t trajectory_count = data.trajectories.x.shape(0);
    struct SliceStats
    {
      size_t sampled_pose_count{0};
      size_t footprint_check_count{0};
      size_t lethal_pose_count{0};
      size_t inscribed_pose_count{0};
      size_t colliding_trajectory_count{0};
      float max_sampled_cost{0.0F};
      bool all_trajectories_collide{true};
    };
    // Parallel slices only read the locked costmap and write their own
    // trajectories' costs, so scores do not depend on the thread count. The
    // uncached Nav2 path shares member scratch geometry and stays serial.
    const bool parallel_safe = !consider_footprint_ || (cache_footprint_geometry_ && grid_.valid());
    std::vector<SliceStats> slice_stats(parallel_safe ? pool_.threads() : 1);
    const auto score_slice = [&](size_t begin, size_t end, size_t slice) {
        SliceStats & stats = slice_stats[slice];
        std::vector<double> oriented_x(scoring_footprint_.size()), oriented_y(scoring_footprint_.size());
        const auto & traj = data.trajectories;
        for (size_t i = begin; i < end; ++i) {
          bool trajectory_collide = false;
          float traj_cost = 0.0F;
          CollisionCost pose_cost;

          for (size_t j = 0; j < traj_len; ++j) {
            pose_cost = configuredCostAtPose(
              traj.x(i, j), traj.y(i, j), traj.yaws(i, j),
              oriented_x.data(), oriented_y.data());
            if (collect_diagnostics) {
              ++stats.sampled_pose_count;
              stats.max_sampled_cost = std::max(stats.max_sampled_cost, pose_cost.cost);
              stats.footprint_check_count += pose_cost.using_footprint ? 1U : 0U;
              stats.lethal_pose_count += isConfiguredCollision(pose_cost.cost) ? 1U : 0U;
              stats.inscribed_pose_count +=
                static_cast<unsigned char>(pose_cost.cost) ==
                nav2_costmap_2d::INSCRIBED_INFLATED_OBSTACLE ? 1U : 0U;
            }
            if (start_collision_) {
              trajectory_collide = true;
              break;
            }
            if (pose_cost.cost < 1.0F) {
              continue;
            }
            if (isConfiguredCollision(pose_cost.cost)) {
              trajectory_collide = true;
              break;
            }
            if (inflation_radius_ == 0.0F || inflation_scale_factor_ == 0.0F) {
              continue;
            }

            const float distance = distanceToConfiguredInflation(pose_cost);
            if (distance < collision_margin_distance_) {
              traj_cost += collision_margin_distance_ - distance;
            } else if (!near_goal) {
              repulsive_cost[i] += inflation_radius_ - distance;
            }
          }

          if (!trajectory_collide) {
            stats.all_trajectories_collide = false;
          } else {
            ++stats.colliding_trajectory_count;
          }
          raw_cost[i] = trajectory_collide ? collision_cost_ : traj_cost;
        }
      };
    if (parallel_safe) {
      pool_.run(trajectory_count, score_slice);
    } else {
      score_slice(0, trajectory_count, 0);
    }
    bool all_trajectories_collide = true;
    for (const auto & stats : slice_stats) {
      sampled_pose_count += stats.sampled_pose_count;
      footprint_check_count += stats.footprint_check_count;
      lethal_pose_count += stats.lethal_pose_count;
      inscribed_pose_count += stats.inscribed_pose_count;
      colliding_trajectory_count += stats.colliding_trajectory_count;
      max_sampled_cost = std::max(max_sampled_cost, stats.max_sampled_cost);
      all_trajectories_collide = all_trajectories_collide && stats.all_trajectories_collide;
    }

    data.costs += xt::pow(
      (critical_weight_ * raw_cost) + (repulsion_weight_ * repulsive_cost / traj_len), power_);
    data.fail_flag = all_trajectories_collide;
    if (collect_diagnostics) {
      publishDiagnostics(
        data, raw_cost, repulsive_cost, traj_len,
        colliding_trajectory_count, sampled_pose_count,
        footprint_check_count, lethal_pose_count, inscribed_pose_count,
        max_sampled_cost, score_start);
    }
  }

  bool shouldCollectDiagnostics(std::chrono::steady_clock::time_point now)
  {
    if (!diagnostic_publisher_ || !diagnostic_publisher_->is_activated() ||
      diagnostic_publisher_->get_subscription_count() == 0 ||
      now - last_diagnostic_publish_ < std::chrono::milliseconds(200))
    {
      return false;
    }
    last_diagnostic_publish_ = now;
    return true;
  }

  static void addValue(
    diagnostic_msgs::msg::DiagnosticStatus & status, const std::string & key,
    const std::string & value)
  {
    diagnostic_msgs::msg::KeyValue entry;
    entry.key = key;
    entry.value = value;
    status.values.push_back(std::move(entry));
  }

  static std::string number(double value)
  {
    return std::to_string(value);
  }

  void publishDiagnostics(
    const CriticData & data, const xt::xtensor<float, 1> & raw_cost,
    const xt::xtensor<float, 1> & repulsive_cost, size_t traj_len,
    size_t colliding_trajectory_count,
    size_t sampled_pose_count, size_t footprint_check_count, size_t lethal_pose_count,
    size_t inscribed_pose_count, float max_sampled_cost,
    std::chrono::steady_clock::time_point score_start)
  {
    if (!diagnostic_publisher_ || !diagnostic_publisher_->is_activated()) {
      return;
    }
    const size_t trajectory_count = data.costs.size();
    double critic_score_sum = 0.0;
    double critic_score_min = std::numeric_limits<double>::infinity();
    double critic_score_max = 0.0;
    double cumulative_score_sum = 0.0;
    double cumulative_score_min = std::numeric_limits<double>::infinity();
    double cumulative_score_max = 0.0;
    for (size_t i = 0; i < trajectory_count; ++i) {
      const double critic_score = std::pow(
        critical_weight_ * raw_cost(i) +
        repulsion_weight_ * repulsive_cost(i) / std::max<size_t>(1, traj_len), power_);
      const double cumulative_score = data.costs(i);
      critic_score_sum += critic_score;
      critic_score_min = std::min(critic_score_min, critic_score);
      critic_score_max = std::max(critic_score_max, critic_score);
      cumulative_score_sum += cumulative_score;
      cumulative_score_min = std::min(cumulative_score_min, cumulative_score);
      cumulative_score_max = std::max(cumulative_score_max, cumulative_score);
    }

    diagnostic_msgs::msg::DiagnosticArray message;
    message.header.stamp = parent_.lock()->now();
    diagnostic_msgs::msg::DiagnosticStatus status;
    status.name = "openflex_mppi_critics/FootprintObstaclesCritic";
    status.hardware_id = parent_name_;
    status.level = data.fail_flag ? diagnostic_msgs::msg::DiagnosticStatus::WARN :
      diagnostic_msgs::msg::DiagnosticStatus::OK;
    status.message = data.fail_flag ? "all sampled trajectories collide" :
      "footprint critic sampled trajectories";
    addValue(status, "trajectory_count", std::to_string(trajectory_count));
    addValue(status, "colliding_trajectories", std::to_string(colliding_trajectory_count));
    addValue(status, "collision_fraction", number(
      trajectory_count == 0 ? 0.0 :
      static_cast<double>(colliding_trajectory_count) / trajectory_count));
    addValue(status, "all_trajectories_collide", data.fail_flag ? "true" : "false");
    addValue(status, "sampled_pose_count", std::to_string(sampled_pose_count));
    addValue(status, "footprint_check_count", std::to_string(footprint_check_count));
    addValue(status, "hard_collision_pose_count", std::to_string(lethal_pose_count));
    addValue(status, "start_collision", start_collision_ ? "true" : "false");
    addValue(status, "inscribed_cost_pose_count", std::to_string(inscribed_pose_count));
    addValue(status, "max_sampled_cost", number(max_sampled_cost));
    addValue(status, "critic_score_min", number(
      trajectory_count == 0 ? 0.0 : critic_score_min));
    addValue(status, "critic_score_mean", number(
      trajectory_count == 0 ? 0.0 : critic_score_sum / trajectory_count));
    addValue(status, "critic_score_max", number(critic_score_max));
    addValue(status, "cumulative_score_min", number(
      trajectory_count == 0 ? 0.0 : cumulative_score_min));
    addValue(status, "cumulative_score_mean", number(
      trajectory_count == 0 ? 0.0 : cumulative_score_sum / trajectory_count));
    addValue(status, "cumulative_score_max", number(cumulative_score_max));
    addValue(status, "score_time_ms", number(
      std::chrono::duration<double, std::milli>(
        std::chrono::steady_clock::now() - score_start).count()));
    message.status.push_back(std::move(status));
    diagnostic_publisher_->publish(message);
  }

  CollisionCost configuredCostAtPose(
    float x, float y, float theta, double * oriented_x, double * oriented_y)
  {
    CollisionCost result;
    result.using_footprint = false;
    unsigned int map_x = 0;
    unsigned int map_y = 0;
    if (!collision_checker_.worldToMap(x, y, map_x, map_y)) {
      result.cost = nav2_costmap_2d::NO_INFORMATION;
      return result;
    }

    if (consider_footprint_ && outlineBlocked(x, y, theta)) {
      result.cost = nav2_costmap_2d::LETHAL_OBSTACLE;
      result.using_footprint = true;
      return result;
    }
    result.cost = static_cast<float>(collision_checker_.pointCost(map_x, map_y));
    if (consider_footprint_ &&
      (result.cost >= possibly_inscribed_cost_ || possibly_inscribed_cost_ < 1.0F))
    {
      if (cache_footprint_geometry_ && grid_.valid()) {
        const double c = std::cos(static_cast<double>(theta));
        const double s = std::sin(static_cast<double>(theta));
        for (size_t i = 0; i < scoring_footprint_.size(); ++i) {
          const auto & point = scoring_footprint_[i];
          oriented_x[i] = x + (point.x * c - point.y * s);
          oriented_y[i] = y + (point.x * s + point.y * c);
        }
        // Nav2's perimeter/cost calculation, reproduced cell for cell, but
        // without the by-value footprint copy Nav2 makes on every call.
        // This does not use center cost as a safety shortcut.
        result.cost = static_cast<float>(openflex_mppi_critics::fastFootprintCost(
          grid_, oriented_x, oriented_y, scoring_footprint_.size()));
      } else if (cache_footprint_geometry_) {
        const double c = std::cos(static_cast<double>(theta));
        const double s = std::sin(static_cast<double>(theta));
        for (size_t i = 0; i < scoring_footprint_.size(); ++i) {
          const auto & point = scoring_footprint_[i];
          oriented_footprint_[i].x = x + (point.x * c - point.y * s);
          oriented_footprint_[i].y = y + (point.x * s + point.y * c);
        }
        result.cost = static_cast<float>(collision_checker_.footprintCost(oriented_footprint_));
      } else {
        result.cost = static_cast<float>(collision_checker_.footprintCostAtPose(
            x, y, theta, costmap_ros_->getRobotFootprint()));
      }
      result.using_footprint = true;
    }
    // Hard collisions are decided exclusively by the shared filled geometry.
    if (consider_footprint_ && result.cost >= 254.0F) {result.cost = 0.0F;}
    return result;
  }

  bool outlineBlocked(double x, double y, double yaw) const
  {
    return openflex_nav_core::polygonBlocked(
      {static_cast<int>(grid_.size_x), static_cast<int>(grid_.size_y), grid_.resolution,
        grid_.origin_x, grid_.origin_y, x, y, yaw, &collision_outline_},
      collision_index_, grid_.cells);
  }

  bool isConfiguredCollision(float cost) const
  {
    using namespace nav2_costmap_2d;
    switch (static_cast<unsigned char>(cost)) {
      case LETHAL_OBSTACLE:
        return true;
      case INSCRIBED_INFLATED_OBSTACLE:
        return !consider_footprint_;
      case NO_INFORMATION:
        return true;
      default:
        return false;
    }
  }

protected:
  // Legacy parameters are read for configuration compatibility; ordinary
  // tracking never relaxes a collision. Explicit recovery owns that policy.
  float start_escape_distance_{0.0F};
  float start_overlap_depth_{0.07F};
  openflex_nav_core::FootprintPolygon collision_outline_;
  bool start_collision_{false};
  openflex_nav_core::LethalGridIndex collision_index_;

private:
  float inflation_inscribed_radius_{0.10F};
  bool cache_footprint_geometry_{true};
  nav2_costmap_2d::Footprint scoring_footprint_, oriented_footprint_;
  int num_threads_{4};
  openflex_mppi_critics::ParallelFor pool_;
  openflex_mppi_critics::CostGridView grid_;
  rclcpp_lifecycle::LifecyclePublisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr
  diagnostic_publisher_;
  std::chrono::steady_clock::time_point last_diagnostic_publish_{};
};

}  // namespace mppi::critics

#endif  // OPENFLEX_MPPI_CRITICS__FOOTPRINT_OBSTACLES_CRITIC_HPP_
