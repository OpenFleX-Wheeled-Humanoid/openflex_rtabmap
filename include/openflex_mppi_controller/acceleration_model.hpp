// Copyright (c) 2022 Samsung Research America, Alexey Budyakov
// Copyright (c) 2025 Open Navigation LLC
// Copyright (c) 2026 OpenArmX
// Licensed under the Apache License, Version 2.0.
#pragma once
#include <algorithm>
#include <array>
#include "openflex_nav_core/motion_limits.hpp"
#include "nav2_mppi_controller/motion_models.hpp"

namespace openflex_mppi_controller
{
// Backport the upstream state-only acceleration rollout to Humble's xtensor
// API. Raw sampled controls stay untouched (upstream clamp_raw_controls=false)
// so low acceleration cannot collapse every sampled command into a deadband.
class AccelerationLimitedOmniModel : public mppi::MotionModel
{
public:
  void initialize(mppi::ParametersHandler * parameters, const std::string & name, float dt)
  {
    dt_ = dt;
    auto get = parameters->getParamGetter(name);
    get(ax_, "ax_max", 0.30f); get(dx_, "ax_min", -0.30f);
    get(ay_, "ay_max", 0.30f); get(dy_, "ay_min", -0.30f);
    get(az_, "az_max", 0.50f);
  }
  // Also usable without ROS for deterministic rollout tests.
  explicit AccelerationLimitedOmniModel(float dt = 0.05f) : dt_(dt) {}
  bool isHolonomic() override {return true;}
  std::array<double, 3> accelerationLimits() const {return {ax_, ay_, az_};}
  std::array<double, 3> brakingLimits() const {return {std::abs(dx_), std::abs(dy_), az_};}
  void predict(mppi::models::State & state) override
  {
    for (size_t sample = 0; sample < state.vx.shape()[0]; ++sample) {
      for (size_t step = 1; step < state.vx.shape()[1]; ++step) {
        const float vx = state.vx(sample, step - 1);
        const float vy = state.vy(sample, step - 1);
        const float wz = state.wz(sample, step - 1);
        state.vx(sample, step) = bounded(state.cvx(sample, step - 1), vx, ax_, dx_);
        state.vy(sample, step) = bounded(state.cvy(sample, step - 1), vy, ay_, dy_);
        state.wz(sample, step) = std::clamp(
          state.cwz(sample, step - 1), wz - az_ * dt_, wz + az_ * dt_);
      }
    }
  }
private:
  float bounded(float desired, float previous, float accel, float decel) const
  {
    return static_cast<float>(openflex_nav_core::boundedVelocity(
      desired, previous, accel, std::abs(decel), dt_));
  }
  float dt_, ax_{0.30f}, dx_{-0.30f}, ay_{0.30f}, dy_{-0.30f}, az_{0.50f};
};
}
