// Copyright 2026 OpenArmX. Licensed under the Apache License, Version 2.0.
#pragma once
#include <algorithm>
#include <array>
#include <atomic>
#include <cmath>
#include <iomanip>
#include <limits>
#include <sstream>
#include <vector>
#include "nav2_mppi_controller/optimizer.hpp"
#include "openflex_mppi_controller/acceleration_model.hpp"
#include "openflex_mppi_controller/command_continuity.hpp"
#include "openflex_mppi_controller/planar_speed_limit.hpp"

namespace openflex_mppi_controller
{
class InspectableCriticManager : public mppi::CriticManager
{
public:
  // WS5 could also record per-critic deltas here for the MPPI decision trace
  // (navigation logging). That recording path is removed in this package; the
  // scoring path below is WS5's unrecorded path, unchanged.
  void score(mppi::CriticData & data)
  {
    for (const auto & critic : critics_) {
      if (data.fail_flag) {break;}
      critic->score(data);
    }
  }
};
// Upstream sampling/update, independent runtime ceilings and a bounded cost
// on changes between commands actually returned by this controller.
class IndependentLimitsOptimizer : public mppi::Optimizer
{
public:
  // Mirrors Humble 1.1.20 Optimizer::initialize, using the observable manager.
  void initialize(rclcpp_lifecycle::LifecycleNode::WeakPtr parent, const std::string & name,
    std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros,
    mppi::ParametersHandler * parameters)
  {
    parent_ = parent; name_ = name; costmap_ros_ = costmap_ros;
    costmap_ = costmap_ros_->getCostmap(); parameters_handler_ = parameters;
    logger_ = parent_.lock()->get_logger();
    getParams();
    auto get = parameters->getParamGetter(name + ".CommandContinuity");
    get(continuity_.enabled, "enabled", false);
    get(continuity_.weight, "cost_weight", 0.6);
    get(continuity_.timeout, "reference_timeout", 0.25);
    configureNoiseScaling(parameters, name);
    inspectable_manager_.on_configure(parent_, name_, costmap_ros_, parameters_handler_);
    noise_generator_.initialize(settings_, isHolonomic(), name_, parameters_handler_);
    reset();
  }
  void clearCommandHistory() {continuity_.clear();}
  void reset()
  {
    mppi::Optimizer::reset();
    clearCommandHistory();
  }
  // Mirrors Humble's evaluation order. Each critic is called exactly once.
  geometry_msgs::msg::TwistStamped evaluate(
    const geometry_msgs::msg::PoseStamped & pose, const geometry_msgs::msg::Twist & speed,
    const nav_msgs::msg::Path & plan, nav2_core::GoalChecker * checker)
  {
    prepare(pose, speed, plan, checker);
    const double cycle_time = parent_.lock()->now().seconds();
    if (execution_model_) {
      continuity_.acceleration = execution_model_->accelerationLimits();
      continuity_.braking = execution_model_->brakingLimits();
    }
    do {
      for (size_t iteration = 0; iteration < settings_.iteration_count; ++iteration) {
        generateNoisedTrajectories();
        constrainPlanarSamples();
        execution_context_.commands.resize(costs_.size());
        for (size_t sample = 0; sample < costs_.size(); ++sample) {
          execution_context_.commands[sample] = predictCandidateCommand(
            state_, sample, control_history_, settings_);
        }
        {
          openflex_mppi_critics::execution::Scope scope(execution_context_);
          inspectable_manager_.score(critics_data_);
        }
        if (!critics_data_.fail_flag) {
          for (size_t sample = 0; sample < costs_.size(); ++sample) {
            const float cost = continuity_.cost(
              execution_context_.commands[sample], cycle_time, settings_.model_dt);
            costs_(sample) += cost;
          }
        }
        updateControlSequence();
      }
    } while (fallback(critics_data_.fail_flag));
    mppi::utils::savitskyGolayFilter(control_sequence_, control_history_, settings_);
    auto command = getControlFromSequenceAsTwist(plan.header.stamp);
    clampPlanarSpeed(
      command.twist.linear.x, command.twist.linear.y, activePlanarLimit());
    continuity_.remember(
      {command.twist.linear.x, command.twist.linear.y, command.twist.angular.z}, cycle_time);
    if (settings_.shift_control_sequence) {shiftControlSequence();}
    return command;
  }
  // Read-only view of the command-continuity state, for unit tests.
  const CommandContinuity & continuity() const {return continuity_;}
  void configureExecutionModel(mppi::ParametersHandler * parameters, const std::string & name)
  {
    auto model = std::make_shared<AccelerationLimitedOmniModel>();
    model->initialize(parameters, name, settings_.model_dt);
    motion_model_ = model;
    execution_model_ = model;
  }
  void setSpeedLimit(double value, bool percentage)
  {
    if (!std::isfinite(value) || value < 0.0) {return;}
    linear_limit_.store(percentage ? settings_.base_constraints.vx_max * value / 100.0 : value);
  }
  void setYawLimit(double value)
  {
    if (std::isfinite(value) && value > 0.0) {yaw_limit_.store(value);}
  }
  void applyLimits()
  {
    auto & c = settings_.constraints;
    c = settings_.base_constraints;
    const double linear = linear_limit_.load();
    if (linear > 0.0) {
      c.vx_max = std::min<double>(c.vx_max, linear);
      c.vx_min = std::max<double>(c.vx_min, -linear);
      c.vy = std::min<double>(c.vy, linear);
    }
    c.wz = std::min<double>(c.wz, yaw_limit_.load());
    scaleNoiseToLimits();
  }
  // Sampling spread per unit of the active ceiling. The operator moves the speed and
  // yaw ceilings at any time; a fixed spread is either wider than the whole allowed
  // range at low speed (most samples clipped, so the averaged command jumps between
  // cycles) or too narrow to find a sideways move or a turn at high speed.
  struct NoiseScaling
  {
    bool enabled{true};
    double vx_ratio{0.40};
    double vy_ratio{0.20};
    double wz_ratio{0.16};
    double min_vx{0.03};
    double min_vy{0.02};
    double min_wz{0.04};
  };
  void configureNoiseScaling(mppi::ParametersHandler * parameters, const std::string & name)
  {
    auto get = parameters->getParamGetter(name + ".NoiseScaling");
    get(noise_scaling_.enabled, "enabled", true, mppi::ParameterType::Static);
    get(noise_scaling_.vx_ratio, "vx_ratio", 0.40, mppi::ParameterType::Static);
    get(noise_scaling_.vy_ratio, "vy_ratio", 0.20, mppi::ParameterType::Static);
    get(noise_scaling_.wz_ratio, "wz_ratio", 0.16, mppi::ParameterType::Static);
    get(noise_scaling_.min_vx, "min_vx_std", 0.03, mppi::ParameterType::Static);
    get(noise_scaling_.min_vy, "min_vy_std", 0.02, mppi::ParameterType::Static);
    get(noise_scaling_.min_wz, "min_wz_std", 0.04, mppi::ParameterType::Static);
  }
  const mppi::models::SamplingStd & samplingStd() const {return settings_.sampling_std;}
  void scaleNoiseToLimits()
  {
    if (!noise_scaling_.enabled) {return;}
    const auto & c = settings_.constraints;
    const double linear = std::max(0.0f, c.vx_max);
    mppi::models::SamplingStd target{
      static_cast<float>(std::max(noise_scaling_.min_vx, noise_scaling_.vx_ratio * linear)),
      static_cast<float>(std::max(noise_scaling_.min_vy, noise_scaling_.vy_ratio * std::max(0.0f, c.vy))),
      static_cast<float>(std::max(noise_scaling_.min_wz, noise_scaling_.wz_ratio * std::max(0.0f, c.wz)))};
    auto & current = settings_.sampling_std;
    const auto changed = [](float a, float b) {return std::abs(a - b) > 0.02F * std::max(a, b);};
    if (!changed(current.vx, target.vx) && !changed(current.vy, target.vy) &&
      !changed(current.wz, target.wz))
    {
      return;
    }
    // The control cost reads the same spread, so the two stay consistent. Only the
    // noise is regenerated: the control sequence and history are kept.
    current = target;
    if (motion_model_) {  // set once initialized; until then only the spread is stored
      noise_generator_.reset(settings_, isHolonomic());
    }
  }
private:
  double activePlanarLimit() const
  {
    const auto & constraints = settings_.constraints;
    const double physical = std::min<double>(constraints.vx_max, constraints.vy);
    const double requested = linear_limit_.load();
    return requested > 0.0 ? std::min(requested, physical) : physical;
  }
  void constrainPlanarSamples()
  {
    if (!isHolonomic()) {return;}
    const double limit = activePlanarLimit();
    for (size_t sample = 0; sample < state_.cvx.shape()[0]; ++sample) {
      for (size_t step = 0; step < state_.cvx.shape()[1]; ++step) {
        clampPlanarSpeed(state_.cvx(sample, step), state_.cvy(sample, step), limit);
      }
    }
    updateStateVelocities(state_);
    integrateStateVelocities(generated_trajectories_, state_);
  }
  InspectableCriticManager inspectable_manager_;
  CommandContinuity continuity_;
  openflex_mppi_critics::execution::Context execution_context_;
  std::shared_ptr<AccelerationLimitedOmniModel> execution_model_;
  std::atomic<double> linear_limit_{0.0};  // Nav2 NO_SPEED_LIMIT
  std::atomic<double> yaw_limit_{1.0};
  NoiseScaling noise_scaling_;
};
}
