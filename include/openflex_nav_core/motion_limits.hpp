#pragma once
#include <algorithm>
#include <cmath>
namespace openflex_nav_core
{
// Direction-aware per-axis acceleration/braking, shared by rollout and guard.
inline double boundedVelocity(double target, double previous, double acceleration, double braking, double dt)
{
  const bool positive = previous > 0.0 || (previous == 0.0 && target >= 0.0);
  const double lower = previous - (positive ? braking : acceleration) * dt;
  const double upper = previous + (positive ? acceleration : braking) * dt;
  return std::clamp(target, lower, upper);
}
}
