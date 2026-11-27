// Copyright 2026 OpenFlex contributors
// Licensed under the Apache License, Version 2.0.

#include <cmath>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>
#include <vector>

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "nav2_core/global_planner.hpp"
#include "nav2_costmap_2d/costmap_2d_ros.hpp"
#include "nav2_util/node_utils.hpp"
#include "nav_msgs/msg/path.hpp"
#include "openflex_nav_core/motion_cost_params.hpp"
#include "openflex_se2_planner/se2_search.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"
#include "tf2_ros/buffer.h"

namespace openflex_se2_planner
{
namespace
{
double yawOf(const geometry_msgs::msg::Quaternion & q)
{
  return std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
}
}  // namespace

class Se2Planner : public nav2_core::GlobalPlanner
{
public:
  void configure(
    const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent, std::string name,
    std::shared_ptr<tf2_ros::Buffer>,
    std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros) override
  {
    costmap_ros_ = costmap_ros;
    auto node = parent.lock();
    logger_ = node->get_logger();
    clock_ = node->get_clock();
    params_.motion = openflex_nav_core::loadMotionCostParams(node);
    const auto load = [&](const std::string & key, auto & value) {
        nav2_util::declare_parameter_if_not_declared(
          node, name + "." + key, rclcpp::ParameterValue(value));
        node->get_parameter(name + "." + key, value);
      };
    load("heading_bins", params_.heading_bins);
    load("search_step", params_.search_step);
    load("fine_search_step", params_.fine_search_step);
    load("tolerance", params_.goal_tolerance);
    load("allow_unknown", params_.allow_unknown);
    load("max_planning_time", params_.max_planning_time);
    load("heuristic_weight", params_.heuristic_weight);
    load("escape_distance", params_.escape_distance);
    load("occupied_goal_search_radius", params_.occupied_goal_search_radius);
    load("corner_radius", params_.corner_radius);
    load("band_penalty", params_.band_penalty);
    load("max_shortcut_deviation", params_.max_shortcut_deviation);
    load("pose_spacing", params_.pose_spacing);
    load("pose_yaw_spacing", params_.pose_yaw_spacing);
    // omni keeps heading free inside the perception sector; heading_forward makes the
    // route face along its travel. Set by the navigation launch's motion_mode.
    std::string mode = openflex_nav_core::motionModeName(params_.mode);
    load("motion_mode", mode);
    if (!openflex_nav_core::parseMotionMode(mode, params_.mode)) {
      throw std::runtime_error(
              name + ".motion_mode must be omni or heading_forward, not '" + mode + "'");
    }
    double forward_tolerance_deg = params_.forward_tolerance * 180.0 / openflex_nav_core::kPi;
    load("forward_heading_tolerance_deg", forward_tolerance_deg);
    params_.forward_tolerance = forward_tolerance_deg * openflex_nav_core::kPi / 180.0;
    load("forward_off_axis_speed", params_.forward_off_axis_speed);
    load("forward_off_axis_penalty", params_.forward_off_axis_penalty);
    RCLCPP_INFO(
      logger_, "SE(2) planner motion mode: %s", openflex_nav_core::motionModeName(params_.mode));
  }

  void cleanup() override {costmap_ros_.reset();}
  void activate() override {}
  void deactivate() override {}

  nav_msgs::msg::Path createPlan(
    const geometry_msgs::msg::PoseStamped & start,
    const geometry_msgs::msg::PoseStamped & goal) override
  {
    nav_msgs::msg::Path path;
    path.header.stamp = clock_->now();
    path.header.frame_id = costmap_ros_->getGlobalFrameID();

    // Plan on a copy, so a slow search never holds up costmap updates.
    GridView grid;
    {
      auto * costmap = costmap_ros_->getCostmap();
      std::unique_lock<nav2_costmap_2d::Costmap2D::mutex_t> lock(*costmap->getMutex());
      grid.width = static_cast<int>(costmap->getSizeInCellsX());
      grid.height = static_cast<int>(costmap->getSizeInCellsY());
      grid.resolution = costmap->getResolution();
      grid.origin_x = costmap->getOriginX();
      grid.origin_y = costmap->getOriginY();
      cells_.assign(
        costmap->getCharMap(),
        costmap->getCharMap() + static_cast<size_t>(grid.width) * grid.height);
    }
    grid.cells = cells_.data();

    std::vector<FootprintSample> footprint;
    for (const auto & point : costmap_ros_->getRobotFootprint()) {
      footprint.push_back({point.x, point.y});
    }
    search_.setFootprint(footprint);

    const Pose2 from{start.pose.position.x, start.pose.position.y, yawOf(start.pose.orientation)};
    const Pose2 to{goal.pose.position.x, goal.pose.position.y, yawOf(goal.pose.orientation)};
    const SearchResult result = search_.plan(grid, from, to, params_);
    if (!result.found) {
      RCLCPP_WARN(
        logger_, "No path to (%.2f, %.2f): %s (%d expansions)", to.x, to.y, result.error.c_str(),
        result.expansions);
      return path;
    }
    if (result.start_overlaps) {
      RCLCPP_WARN(logger_, "Robot footprint already touches an obstacle at the start");
    }
    if (result.goal_moved) {
      RCLCPP_WARN(
        logger_, "Goal (%.2f, %.2f) is occupied; driving to the nearest free pose (%.2f, %.2f), "
        "%.2f m away", to.x, to.y, result.goal.x, result.goal.y,
        std::hypot(result.goal.x - to.x, result.goal.y - to.y));
    }
    if (result.blind_distance > 0.5) {
      RCLCPP_WARN(
        logger_, "This route backs up %.2f m outside the perception sector: nothing cheaper exists",
        result.blind_distance);
    }
    path.poses.reserve(result.poses.size());
    for (const auto & pose : result.poses) {
      geometry_msgs::msg::PoseStamped stamped;
      stamped.header = path.header;
      stamped.pose.position.x = pose.x;
      stamped.pose.position.y = pose.y;
      stamped.pose.orientation.z = std::sin(0.5 * pose.yaw);
      stamped.pose.orientation.w = std::cos(0.5 * pose.yaw);
      path.poses.push_back(stamped);
    }
    RCLCPP_DEBUG(
      logger_, "Path of %zu poses, %.1f s, %d expansions", path.poses.size(), result.cost,
      result.expansions);
    return path;
  }

private:
  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros_;
  rclcpp::Logger logger_{rclcpp::get_logger("Se2Planner")};
  rclcpp::Clock::SharedPtr clock_;
  SearchParams params_;
  Se2Search search_;
  std::vector<unsigned char> cells_;
};

}  // namespace openflex_se2_planner

PLUGINLIB_EXPORT_CLASS(openflex_se2_planner::Se2Planner, nav2_core::GlobalPlanner)
