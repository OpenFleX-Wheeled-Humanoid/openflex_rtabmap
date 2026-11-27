// Copyright 2026 OpenFlex contributors
// Licensed under the Apache License, Version 2.0.
//
// SE(2) lattice search with the shared motion cost, followed by any-angle
// shortcutting. Holds no ROS state, so it can be replayed offline.

#ifndef OPENFLEX_SE2_PLANNER__SE2_SEARCH_HPP_
#define OPENFLEX_SE2_PLANNER__SE2_SEARCH_HPP_

#include <cstdint>
#include <string>
#include <vector>

#include "openflex_nav_core/motion_cost.hpp"
#include "openflex_nav_core/polygon_collision.hpp"

namespace openflex_se2_planner
{

using openflex_nav_core::FootprintSample;
using openflex_nav_core::MotionCostParams;
using openflex_nav_core::MotionMode;
using openflex_nav_core::Pose2;

struct GridView
{
  int width{0};
  int height{0};
  double resolution{0.05};
  double origin_x{0.0};
  double origin_y{0.0};
  const uint8_t * cells{nullptr};

  // Same rounding and bounds as Costmap2D::worldToMap.
  bool toCell(double wx, double wy, int & mx, int & my) const
  {
    if (wx < origin_x || wy < origin_y) {
      return false;
    }
    mx = static_cast<int>((wx - origin_x) / resolution);
    my = static_cast<int>((wy - origin_y) / resolution);
    return mx < width && my < height;
  }

  uint8_t at(int mx, int my) const {return cells[my * width + mx];}
};

struct SearchParams
{
  MotionCostParams motion;
  int heading_bins{32};
  double search_step{0.10};       // m, lattice pitch of the first attempt
  double fine_search_step{0.05};  // m, retried when the coarse lattice finds nothing
  double goal_tolerance{0.05};    // m
  bool allow_unknown{false};
  double max_planning_time{2.0};  // s, whole plan including the fine retry
  double heuristic_weight{1.1};
  double escape_distance{0.30};   // m around the start where a touching robot may leave
  // m around an occupied goal searched for the nearest free, reachable pose
  double occupied_goal_search_radius{2.0};
  double corner_radius{0.25};     // m
  // s per metre the robot centre spends in the costmap's inflation band (cost 1-253). Far
  // above the clearance cost, so the route keeps to free cells wherever they connect and
  // enters the band only where free space is too narrow (2026-11-12: routes skimmed the
  // band beside obstacles although a free route existed).
  double band_penalty{30.0};
  // m a shortcut may pass from the searched vertices it replaces when the straight move
  // brings the body near inflation, so straightening removes lattice zigzags without
  // cutting the corners the search went around. Clear of inflation it is not limited.
  double max_shortcut_deviation{0.10};
  double pose_spacing{0.05};      // m
  double pose_yaw_spacing{0.10};  // rad
  MotionMode mode{MotionMode::kOmni};
  // heading_forward only. The search lets travel stray this far from the front (a little
  // over one heading bin, so the lattice can turn while it moves); the returned route
  // then faces exactly along its travel.
  double forward_tolerance{0.26};      // rad
  double forward_off_axis_speed{0.05};   // m/s charged for travel outside that cone
  double forward_off_axis_penalty{10.0};  // s per entry: backing out of a dead end, not a side step
};

struct SearchResult
{
  bool found{false};
  std::string error;
  std::vector<Pose2> poses;
  double cost{0.0};               // s, shared motion cost of the returned poses
  double blind_distance{0.0};     // m driven outside the perception sector
  int expansions{0};
  double search_step{0.0};
  bool start_overlaps{false};     // the robot already touches an obstacle at the start
  bool goal_moved{false};         // the goal was occupied; poses end at the nearest free pose
  Pose2 goal;                     // the pose the route ends at
};

class Se2Search
{
public:
  // Footprint vertices in the robot frame, padding included.
  void setFootprint(const std::vector<FootprintSample> & footprint);

  SearchResult plan(
    const GridView & grid, const Pose2 & start, const Pose2 & goal, const SearchParams & params);

  // Filled rectangle/cell-square collision, shared with MPPI and the final guard.
  bool outlineHitsLethal(
    const GridView & grid, const Pose2 & pose, bool allow_unknown,
    const openflex_nav_core::LethalGridIndex * index = nullptr) const;

private:
  std::vector<FootprintSample> footprint_;
  openflex_nav_core::FootprintPolygon outline_;
  std::vector<FootprintSample> samples_;
  double inscribed_{0.0};
  double circumscribed_{0.0};
};

}  // namespace openflex_se2_planner

#endif  // OPENFLEX_SE2_PLANNER__SE2_SEARCH_HPP_
