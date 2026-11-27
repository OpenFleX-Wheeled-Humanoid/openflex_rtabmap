// Vendored from WS5 swerve_controller (include/swerve_controller/swerve_actuation.hpp,
// untracked file in the WS5 working tree as of 2026-11-16). openflex_all's swerve_controller
// does not ship this header; SwerveFeasibilityCritic needs it to model the WS5
// steering selection. Header-only; uses SwerveModuleState from all's swerve_controller.
#ifndef OPENFLEX_RTABMAP__SWERVE_ACTUATION_COMPAT_HPP_
#define OPENFLEX_RTABMAP__SWERVE_ACTUATION_COMPAT_HPP_

#include <algorithm>
#include <array>
#include <cmath>
#include "swerve_controller/swerve_drive_kinematics.hpp"

namespace swerve_controller
{
inline double normalizeAngle(double angle)
{
  return std::atan2(std::sin(angle), std::cos(angle));
}

inline double shortestAngularDistance(double from, double to)
{
  return normalizeAngle(to - from);
}

struct SteeringCandidate
{
  double speed = 0.0;
  double angle = 0.0;
  double turn = 0.0;
  double clamp_error = 0.0;
  double cost = 0.0;
};

// A clipped forward solution is still useful near the +/-90 degree mechanical
// boundary. Rejecting it outright makes a tiny command perturbation select the
// equivalent reverse family and creates a 180 degree steering jump. A larger
// penalty still prefers the exact reverse vector when clipping is substantial.
inline constexpr double kSteeringClampPenalty = 8.0;

// Keep the previous equivalent vector until the alternative is clearly
// better. This is important at the +/-90 degree boundary, where tiny vx/vy
// changes otherwise switch the wheel between forward and reverse families.
inline SwerveModuleState selectSteering(
  double angle, double speed, double actual, double previous,
  double lower = -1.5708, double upper = 1.5708, double margin = 0.22)
{
  std::array<SteeringCandidate, 2> candidates{};
  for (int reverse = 0; reverse < 2; ++reverse) {
    const double target = std::atan2(
      std::sin(angle + reverse * M_PI), std::cos(angle + reverse * M_PI));

    // Unwrap around the measured angle before applying the mechanical limits.
    // This preserves the short physical turn and makes the clipping cost
    // continuous as the requested vector crosses +/-90 degrees.
    const double delta = shortestAngularDistance(actual, target);
    const double unbounded = actual + delta;
    const double clamped = std::clamp(unbounded, lower, upper);
    const double clamp_error = std::abs(unbounded - clamped);
    const double turn = std::abs(delta);
    candidates[reverse] = {
      reverse ? -speed : speed,
      clamped,
      turn,
      clamp_error,
      turn + kSteeringClampPenalty * clamp_error};
  }

  // The candidate nearest the previous selected angle is the currently
  // latched wheel family. If it is only marginally worse than the alternative
  // relative to the measured angle, retain it for continuity.
  const double forward_previous = std::abs(
    shortestAngularDistance(previous, candidates[0].angle));
  const double reverse_previous = std::abs(
    shortestAngularDistance(previous, candidates[1].angle));
  const int previous_index = forward_previous <= reverse_previous ? 0 : 1;
  const int other_index = 1 - previous_index;
  const double previous_cost = candidates[previous_index].cost;
  const double other_cost = candidates[other_index].cost;
  const int selected_index = (other_cost + margin < previous_cost) ? other_index : previous_index;
  const auto & selected = candidates[selected_index];
  return {selected.speed, selected.angle, selected.clamp_error};
}

inline double steeringSetpointRate(
  double speed, double minimum_rate = 1.5, double rate_per_speed = 6.0,
  double maximum_rate = 4.0)
{
  // Keep the actuator rate configurable and continuous. The rate increases
  // with requested wheel speed, bounded by the RS06 command limit.
  return std::clamp(
    minimum_rate + rate_per_speed * std::abs(speed), minimum_rate, maximum_rate);
}

// All modules share one drive factor, preserving their velocity ratios.
inline double alignedDriveScale(double error, double align, double stop, double exponent)
{
  if (error >= stop) {return 0.0;}
  if (error <= align) {return 1.0;}
  return std::pow(std::max(0.0, std::cos(error)), exponent);
}
}  // namespace swerve_controller
#endif
