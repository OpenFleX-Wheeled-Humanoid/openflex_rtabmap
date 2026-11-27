// Copyright 2026 OpenFlex contributors
// Licensed under the Apache License, Version 2.0.
//
// The one motion cost the global planner and the MPPI critics share, in
// seconds, so both answer "slide or turn?" the same way:
//
//   cost = max(distance / allowed_speed(phi), |yaw change| / yaw_rate)
//            * (1 + clearance penalty + direction preference)
//        + |motion direction change| / wheel realign rate
//        + blind penalty, when moving where the LiDAR cannot see
//
// phi is the motion direction relative to the chassis front. In the omni mode
// heading itself is free: only the direction of travel has to stay inside the
// perception sector. In the heading_forward mode the sector shrinks to a narrow
// cone around the front, so the chassis faces the way it drives.

#ifndef OPENFLEX_NAV_CORE__MOTION_COST_HPP_
#define OPENFLEX_NAV_CORE__MOTION_COST_HPP_

#include <algorithm>
#include <cmath>
#include <string>
#include <vector>

namespace openflex_nav_core
{

constexpr double kPi = 3.14159265358979323846;

struct MotionCostParams
{
  double cruise_speed{0.30};          // m/s inside the clear sector
  double edge_speed{0.10};            // m/s at the visible limit
  double blind_speed{0.10};           // m/s beyond it: slow, so its cost grows with distance
  double clear_angle{kPi / 2.0};      // rad, full speed up to here
  double visible_angle{kPi * 0.75};   // rad, hard limit of the perception sector
  double yaw_rate{0.50};              // rad/s
  double realign_rate{2.0};           // rad/s, wheels re-steering to a new direction
  double clearance_weight{2.0};       // penalty at costmap cost 252
  double direction_preference{0.15};  // penalty at phi = 90 deg, grows with phi^2
  double blind_penalty{2.0};          // s, each entry into the blind sector
  double min_direction_move{0.01};    // m, shorter moves have no usable direction
};

// omni: travel anywhere inside the perception sector, heading free.
// heading_forward: travel along the chassis front; turning on the spot is how it
// changes direction, and backing up is left for escapes.
enum class MotionMode {kOmni, kHeadingForward};

inline bool parseMotionMode(const std::string & text, MotionMode & mode)
{
  if (text == "omni") {
    mode = MotionMode::kOmni;
    return true;
  }
  if (text == "heading_forward") {
    mode = MotionMode::kHeadingForward;
    return true;
  }
  return false;
}

inline const char * motionModeName(MotionMode mode)
{
  return mode == MotionMode::kHeadingForward ? "heading_forward" : "omni";
}

// The heading_forward cost: full speed inside +-tolerance of the front, and any
// move outside it charged like a blind one, slow and with a fixed entry penalty.
inline MotionCostParams headingForwardParams(
  const MotionCostParams & p, double tolerance, double off_axis_speed, double off_axis_penalty)
{
  MotionCostParams forward = p;
  forward.clear_angle = tolerance;
  forward.visible_angle = tolerance;
  forward.edge_speed = p.cruise_speed;
  forward.blind_speed = off_axis_speed;
  forward.blind_penalty = off_axis_penalty;
  forward.direction_preference = 0.0;
  return forward;
}

struct Pose2
{
  double x{0.0};
  double y{0.0};
  double yaw{0.0};
};

struct SegmentCost
{
  double travel{0.0};     // s, including clearance and direction penalties
  double realign{0.0};    // s
  double blind{0.0};      // s
  bool forbidden{false};  // some part of the motion left the perception sector

  double total() const {return travel + realign + blind;}
};

inline double wrapAngle(double angle)
{
  return std::atan2(std::sin(angle), std::cos(angle));
}

// |phi| in [0, pi]: motion direction relative to the chassis front.
inline double motionAngle(double direction, double heading)
{
  return std::abs(wrapAngle(direction - heading));
}

inline double allowedSpeed(double phi, const MotionCostParams & p)
{
  if (phi <= p.clear_angle) {
    return p.cruise_speed;
  }
  if (phi > p.visible_angle) {
    return p.blind_speed;
  }
  const double t = (phi - p.clear_angle) / (p.visible_angle - p.clear_angle);
  return p.cruise_speed + t * (p.edge_speed - p.cruise_speed);
}

inline double clearancePenalty(double costmap_cost, const MotionCostParams & p)
{
  return p.clearance_weight * std::clamp(costmap_cost, 0.0, 252.0) / 252.0;
}

inline double directionPenalty(double phi, const MotionCostParams & p)
{
  const double ratio = phi / (kPi / 2.0);
  return p.direction_preference * ratio * ratio;
}

// Costmap cell value to clearance cost. Unknown space costs a little, not a veto.
inline double cellClearanceCost(unsigned char cell)
{
  constexpr unsigned char kUnknown = 255;
  constexpr double kUnknownClearanceCost = 60.0;
  return cell == kUnknown ? kUnknownClearanceCost : std::min(static_cast<double>(cell), 252.0);
}

// Clearance is judged at the body outline, not the centre: the chassis is wider
// than the inflation radius, so a centre-cell cost barely sees a wall alongside.
struct FootprintSample
{
  double x;
  double y;
};

inline std::vector<FootprintSample> clearanceSamples(const std::vector<FootprintSample> & polygon)
{
  std::vector<FootprintSample> samples;
  samples.reserve(polygon.size() * 2);
  for (size_t i = 0; i < polygon.size(); ++i) {
    const auto & next = polygon[(i + 1) % polygon.size()];
    samples.push_back(polygon[i]);
    samples.push_back({0.5 * (polygon[i].x + next.x), 0.5 * (polygon[i].y + next.y)});
  }
  return samples;
}

// Highest cost under the outline samples. lookup(x, y) returns a costmap cost.
template<typename Lookup>
inline double footprintClearanceCost(
  const std::vector<FootprintSample> & samples, const Pose2 & pose, Lookup && lookup)
{
  const double c = std::cos(pose.yaw);
  const double s = std::sin(pose.yaw);
  double worst = 0.0;
  for (const auto & sample : samples) {
    worst = std::max(
      worst, static_cast<double>(
        lookup(pose.x + sample.x * c - sample.y * s, pose.y + sample.x * s + sample.y * c)));
  }
  return worst;
}

// Cost of one straight move from a to b with heading interpolated along it.
// Heading is what changes phi on a straight line, so sub-steps follow heading
// only and a long straight move at fixed heading stays one exact evaluation.
inline SegmentCost moveCost(const Pose2 & a, const Pose2 & b, double costmap_cost, const MotionCostParams & p)
{
  constexpr double kYawStep = 0.1;
  SegmentCost cost;
  const double dx = b.x - a.x;
  const double dy = b.y - a.y;
  const double distance = std::hypot(dx, dy);
  const double dyaw = wrapAngle(b.yaw - a.yaw);
  const double direction = std::atan2(dy, dx);
  const double clearance = clearancePenalty(costmap_cost, p);
  // Below this a move has no usable direction: sampling jitter around standstill is not
  // a drive into the blind sector.
  const bool measurable = distance >= p.min_direction_move;
  const int steps = std::max(1, static_cast<int>(std::ceil(std::abs(dyaw) / kYawStep)));
  const double step_distance = distance / steps;
  const double step_turn_time = std::abs(dyaw) / steps / p.yaw_rate;
  bool was_blind = false;
  for (int i = 0; i < steps; ++i) {
    double step_time = step_turn_time;
    double preference = 0.0;
    if (step_distance > 1e-9) {
      const double phi = motionAngle(direction, a.yaw + dyaw * (i + 0.5) / steps);
      step_time = std::max(step_time, step_distance / allowedSpeed(phi, p));
      preference = directionPenalty(phi, p);
      const bool blind = measurable && phi > p.visible_angle;
      if (blind && !was_blind) {
        cost.blind += p.blind_penalty;
      }
      was_blind = blind;
      cost.forbidden = cost.forbidden || blind;
    }
    cost.travel += step_time * (1.0 + clearance + preference);
  }
  return cost;
}

// Accumulates a whole trajectory. The planner and the critics both go through
// this, so a given motion costs the same in either of them. Travel is charged over
// stretches of net motion: inside one, back-and-forth sampling noise has no direction
// to judge and no distance to charge, however finely the trajectory is sampled.
class TrajectoryCost
{
public:
  explicit TrajectoryCost(const MotionCostParams & params) : params_(params) {}

  void start(const Pose2 & pose)
  {
    last_ = pose;
    stretch_ = pose;
    stretch_cost_ = 0.0;
    stretch_samples_ = 0;
    anchor_x_ = pose.x;
    anchor_y_ = pose.y;
    has_direction_ = false;
    in_blind_ = false;
    distance_ = 0.0;
    total_ = SegmentCost{};
  }

  void startMoving(const Pose2 & pose, double direction)
  {
    start(pose);
    direction_ = direction;
    has_direction_ = true;
  }

  void add(const Pose2 & next, double costmap_cost)
  {
    constexpr double kYawStretch = 0.1;
    last_ = next;
    stretch_cost_ += costmap_cost;
    ++stretch_samples_;
    if (std::hypot(next.x - stretch_.x, next.y - stretch_.y) >= params_.min_direction_move ||
      std::abs(wrapAngle(next.yaw - stretch_.yaw)) >= kYawStretch)
    {
      closeStretch();
    }
  }

  SegmentCost cost() const
  {
    TrajectoryCost finished(*this);
    finished.closeStretch();
    return finished.total_;
  }

  // Net distance travelled, the distance the cost above was charged for.
  double distance() const
  {
    TrajectoryCost finished(*this);
    finished.closeStretch();
    return finished.distance_;
  }

private:
  void closeStretch()
  {
    if (stretch_samples_ == 0) {
      return;
    }
    const SegmentCost step =
      moveCost(stretch_, last_, stretch_cost_ / stretch_samples_, params_);
    total_.travel += step.travel;
    distance_ += std::hypot(last_.x - stretch_.x, last_.y - stretch_.y);
    stretch_ = last_;
    stretch_cost_ = 0.0;
    stretch_samples_ = 0;

    const double dx = last_.x - anchor_x_;
    const double dy = last_.y - anchor_y_;
    if (std::hypot(dx, dy) < params_.min_direction_move) {
      return;
    }
    const double direction = std::atan2(dy, dx);
    if (has_direction_) {
      total_.realign += std::abs(wrapAngle(direction - direction_)) / params_.realign_rate;
    }
    direction_ = direction;
    has_direction_ = true;
    anchor_x_ = last_.x;
    anchor_y_ = last_.y;

    // Charged per entry, so splitting one blind move into steps does not multiply it.
    const bool blind = step.forbidden || motionAngle(direction, last_.yaw) > params_.visible_angle;
    if (blind && !in_blind_) {
      total_.blind += params_.blind_penalty;
    }
    in_blind_ = blind;
    total_.forbidden = total_.forbidden || blind;
  }

  const MotionCostParams & params_;
  Pose2 last_;
  Pose2 stretch_;
  double stretch_cost_{0.0};
  int stretch_samples_{0};
  double anchor_x_{0.0};
  double anchor_y_{0.0};
  double direction_{0.0};
  double distance_{0.0};
  bool has_direction_{false};
  bool in_blind_{false};
  SegmentCost total_;
};

// A rollout has a fixed duration, so its raw time says nothing about the motion:
// standing still would always win. What the critics compare is the time this
// motion takes above the same distance driven straight at cruise speed.
inline double overheadSeconds(const TrajectoryCost & trajectory, const MotionCostParams & p)
{
  return trajectory.cost().total() - trajectory.distance() / p.cruise_speed;
}

inline SegmentCost pathCost(
  const std::vector<Pose2> & poses, const std::vector<double> & costs, const MotionCostParams & params)
{
  TrajectoryCost trajectory(params);
  if (poses.empty()) {
    return trajectory.cost();
  }
  trajectory.start(poses.front());
  for (size_t i = 1; i < poses.size(); ++i) {
    trajectory.add(poses[i], i - 1 < costs.size() ? costs[i - 1] : 0.0);
  }
  return trajectory.cost();
}

}  // namespace openflex_nav_core

#endif  // OPENFLEX_NAV_CORE__MOTION_COST_HPP_
