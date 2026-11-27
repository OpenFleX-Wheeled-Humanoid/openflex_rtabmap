// Copyright 2026 OpenArmX. Licensed under the Apache License, Version 2.0.
#pragma once
#include <algorithm>
#include <array>
#include <cmath>
#include "nav2_mppi_controller/models/control_sequence.hpp"
#include "nav2_mppi_controller/models/state.hpp"
#include "nav2_mppi_controller/models/optimizer_settings.hpp"
#include "openflex_mppi_critics/execution_context.hpp"
#include "openflex_mppi_controller/planar_speed_limit.hpp"

namespace openflex_mppi_controller
{
using Command = openflex_mppi_critics::execution::Command;

// Evaluate only the head needed for output. Nav2's 9-point filter is in-place:
// filtered step 1 uses the already filtered step 0. Do not average raw step 1
// or independently convolve its neighbors. The full upstream filter remains
// responsible for the actual weighted sequence.
inline Command predictCandidateCommand(
  const mppi::models::State & state, size_t sample,
  const std::array<mppi::models::Control, 4> & history,
  const mppi::models::OptimizerSettings & settings)
{
  const size_t step = settings.shift_control_sequence ? 1 : 0;
  const auto & c = settings.constraints;
  const auto axis = [&](const auto & values, float lower, float upper, auto component) {
      const auto bounded = [&](size_t i) {return std::clamp(values(sample, i), lower, upper);};
      if (values.shape()[1] < 21) {return static_cast<double>(bounded(step));}
      const std::array<float, 9> coefficients{
        -21.0f / 231, 14.0f / 231, 39.0f / 231, 54.0f / 231, 59.0f / 231,
        54.0f / 231, 39.0f / 231, 14.0f / 231, -21.0f / 231};
      const auto filter = [&](const std::array<float, 9> & values) {
          float result = 0.0f;
          for (size_t i = 0; i < 9; ++i) {result += coefficients[i] * values[i];}
          return result;
        };
      const float first = filter({component(history[0]), component(history[1]),
        component(history[2]), component(history[3]), bounded(0), bounded(1),
        bounded(2), bounded(3), bounded(4)});
      return static_cast<double>(step == 0 ? first : filter({component(history[1]),
        component(history[2]), component(history[3]), first, bounded(1), bounded(2),
        bounded(3), bounded(4), bounded(5)}));
    };
  Command result{
    axis(state.cvx, c.vx_min, c.vx_max, [](const auto & u) {return u.vx;}),
    axis(state.cvy, -c.vy, c.vy, [](const auto & u) {return u.vy;}),
    axis(state.cwz, -c.wz, c.wz, [](const auto & u) {return u.wz;})};
  clampPlanarSpeed(result[0], result[1], std::min<double>(c.vx_max, c.vy));
  return result;
}

class CommandContinuity
{
public:
  bool enabled{false};
  double weight{0.6};  // Total bound for all three axes, not a per-axis charge.
  double timeout{0.25};
  Command acceleration{0.30, 0.30, 0.50};
  Command braking{0.45, 0.45, 0.50};

  void clear() {valid_ = false;}
  void remember(const Command & command, double now)
  {
    previous_ = command; stamp_ = now; valid_ = std::isfinite(now);
    for (double v : command) {valid_ = valid_ && std::isfinite(v);}
  }
  bool hasReference(double now) const
  {
    return valid_ && now > stamp_ && now - stamp_ <= timeout;
  }
  const Command & reference() const {return previous_;}
  double cost(const Command & command, double now, double model_dt) const
  {
    if (!enabled || !hasReference(now) || !std::isfinite(weight) || weight <= 0.0) {
      return 0.0;
    }
    const double dt = std::max(model_dt, now - stamp_);
    double squared_excess = 0.0;
    for (size_t axis = 0; axis < 3; ++axis) {
      const double delta = command[axis] - previous_[axis];
      const bool slowing = previous_[axis] * delta < 0.0;
      const double allowance = std::max(1e-6,
        (slowing ? braking[axis] : acceleration[axis]) * dt);
      const double excess = std::max(0.0, std::abs(delta) / allowance - 1.0);
      squared_excess += excess * excess;
    }
    // Bounded, direction-symmetric, and zero throughout an achievable ramp.
    // A sufficiently better/safe trajectory can always outweigh this term.
    return weight * (1.0 - 1.0 / (1.0 + squared_excess));
  }
private:
  Command previous_{};
  double stamp_{0.0};
  bool valid_{false};
};
}
