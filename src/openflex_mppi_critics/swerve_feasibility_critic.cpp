#include <array>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstring>
#include <limits>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>
#include "diagnostic_msgs/msg/diagnostic_array.hpp"
#include "diagnostic_msgs/msg/diagnostic_status.hpp"
#include "diagnostic_msgs/msg/key_value.hpp"
#include "nav2_mppi_controller/critic_function.hpp"
#include "nav2_costmap_2d/footprint_collision_checker.hpp"
#include "openflex_mppi_critics/execution_context.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "rclcpp_lifecycle/lifecycle_publisher.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "swerve_controller_compat/swerve_actuation.hpp"
#include "openflex_nav_core/polygon_collision.hpp"
#include "openflex_mppi_critics/fast_footprint_cost.hpp"
#include "openflex_mppi_critics/lethal_grid_index.hpp"
#include "openflex_mppi_critics/parallel_for.hpp"

namespace mppi::critics
{
// The two equivalent wheel vectors of a requested module angle, computed
// exactly as swerve_controller::selectSteering() does. They depend only on the
// requested angle, which is constant over a held-command rollout, so the
// rollout computes them once instead of at every step.
inline std::array<double, 2> steeringCandidateTargets(double angle)
{
  std::array<double, 2> targets{};
  for (int reverse = 0; reverse < 2; ++reverse) {
    targets[reverse] = std::atan2(
      std::sin(angle + reverse * M_PI), std::cos(angle + reverse * M_PI));
  }
  return targets;
}

// swerve_controller::selectSteering() with its two candidate targets supplied
// by steeringCandidateTargets(); otherwise identical, line for line.
inline swerve_controller::SwerveModuleState selectSteeringFromTargets(
  const std::array<double, 2> & targets, double speed, double actual, double previous,
  double lower, double upper, double margin)
{
  using swerve_controller::kSteeringClampPenalty;
  using swerve_controller::shortestAngularDistance;
  std::array<swerve_controller::SteeringCandidate, 2> candidates{};
  for (int reverse = 0; reverse < 2; ++reverse) {
    const double target = targets[reverse];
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

class SwerveFeasibilityCritic : public CriticFunction
{
public:
  void initialize() override
  {
    auto get = parameters_handler_->getParamGetter(name_);
    get(weight_, "cost_weight", 4.0);
    get(terminal_weight_, "terminal_cost_weight", 0.10);
    get(terminal_distance_, "terminal_distance", 0.50);
    get(horizon_, "prediction_horizon", 0.60);
    get(feedback_timeout_, "feedback_timeout", 0.50);
    get(collision_cost_, "collision_cost", 10000.0);
    get(half_wheelbase_, "half_wheelbase", 0.21);
    get(half_track_, "half_track", 0.2735);
    get(wheel_radius_, "wheel_radius", 0.075);
    get(steering_align_threshold_, "steering_align_threshold", 0.20);
    get(steering_global_stop_threshold_, "steering_global_stop_threshold", 0.80);
    get(steering_global_slowdown_exponent_, "steering_global_slowdown_exponent", 1.5);
    get(module_speed_deadband_, "module_speed_deadband", 0.02);
    get(preferred_module_speed_, "preferred_module_speed", 0.04);
    get(steering_setpoint_rate_min_, "steering_setpoint_rate_min", 1.5);
    get(steering_setpoint_rate_per_speed_, "steering_setpoint_rate_per_speed", 6.0);
    get(steering_setpoint_rate_max_, "steering_setpoint_rate_max", 4.0);
    get(steering_command_deadband_, "steering_command_deadband", 0.02);
    get(low_speed_steering_command_deadband_, "low_speed_steering_command_deadband", 0.02);
    get(low_speed_steering_deadband_speed_, "low_speed_steering_deadband_speed", 0.16);
    get(steering_solution_switch_margin_, "steering_solution_switch_margin", 0.22);
    get(max_wheel_speed_, "max_wheel_speed", 1.2);
    get(wheel_accel_limit_, "wheel_accel_limit", 1.0);
    get(deadband_violation_cost_weight_, "deadband_violation_cost_weight", 300.0);
    // Trajectories are scored in parallel slices; 1 restores single-threaded scoring.
    get(num_threads_, "num_threads", 4);
    pool_.resize(static_cast<size_t>(std::max(1, num_threads_)));
    auto node = parent_.lock();
    diagnostic_publisher_ = node->create_publisher<diagnostic_msgs::msg::DiagnosticArray>(
      "/rtabmap/mppi_swerve_critic", rclcpp::QoS(1));
    // Critics have no activate callback in Humble. Scoring itself only runs
    // while the controller is active, so activate this diagnostic publisher here.
    diagnostic_publisher_->on_activate();
    subscription_ = node->create_subscription<sensor_msgs::msg::JointState>(
      "/joint_states", rclcpp::SensorDataQoS().keep_last(1),
      [this](const sensor_msgs::msg::JointState::SharedPtr msg) {
        std::array<double, 4> angles{};
        std::array<double, 4> speeds{};
        constexpr std::array<const char *, 4> names{
          "fl_steering_joint", "fr_steering_joint", "bl_steering_joint", "br_steering_joint"};
        constexpr std::array<const char *, 4> wheel_names{
          "fl_wheel_joint", "fr_wheel_joint", "bl_wheel_joint", "br_wheel_joint"};
        for (size_t i = 0; i < names.size(); ++i) {
          const auto it = std::find(msg->name.begin(), msg->name.end(), names[i]);
          if (it == msg->name.end()) {return;}
          const auto index = static_cast<size_t>(it - msg->name.begin());
          if (index >= msg->position.size() || !std::isfinite(msg->position[index])) {return;}
          angles[i] = msg->position[index];
          const auto wheel = std::find(msg->name.begin(), msg->name.end(), wheel_names[i]);
          if (wheel == msg->name.end()) {return;}
          const auto wheel_index = static_cast<size_t>(wheel - msg->name.begin());
          if (wheel_index >= msg->velocity.size() || !std::isfinite(msg->velocity[wheel_index])) {return;}
          speeds[i] = msg->velocity[wheel_index] * wheel_radius_;
        }
        std::lock_guard<std::mutex> lock(mutex_);
        actual_ = angles;
        speeds_ = speeds;
        feedback_at_ = parent_.lock()->now().seconds();
      });
    RCLCPP_INFO(logger_, "Swerve feasibility critic: measured steering, %.2f s execution horizon", horizon_);
  }

  void score(CriticData & data) override
  {
    if (!enabled_) {return;}
    const auto score_start = std::chrono::steady_clock::now();
    const bool collect_diagnostics = shouldCollectDiagnostics(score_start);
    std::array<double, 4> initial;
    std::array<double, 4> initial_speeds;
    double feedback_age = 0.0;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      feedback_age = parent_.lock()->now().seconds() - feedback_at_;
      if (feedback_age > feedback_timeout_) {
        RCLCPP_WARN_THROTTLE(logger_, *parent_.lock()->get_clock(), 5000,
          "Swerve feasibility: steering feedback unavailable or stale");
        if (collect_diagnostics) {
          publishFeedbackStatus(feedback_age, score_start);
        }
        return;  // The hardware alignment interlock remains authoritative.
      }
      initial = actual_;
      initial_speeds = speeds_;
    }
    using namespace swerve_controller;
    const std::array<ModulePosition, 4> positions{{
      {half_wheelbase_, half_track_}, {half_wheelbase_, -half_track_},
      {-half_wheelbase_, half_track_}, {-half_wheelbase_, -half_track_}}};
    SwerveDriveKinematics kinematics;
    const std::array<double, 4> lower{-1.5708, -1.5708, -1.5708, -1.5708};
    const std::array<double, 4> upper{1.5708, 1.5708, 1.5708, 1.5708};
    kinematics.configure(positions, lower, upper);
    const auto footprint = costmap_ros_->getRobotFootprint();
    const auto map_copy_start = std::chrono::steady_clock::now();
    size_t map_width = 0;
    size_t map_height = 0;
    size_t map_cell_count = 0;
    std::vector<unsigned char> map_cells;
    double map_resolution = 0.0;
    double map_origin_x = 0.0;
    double map_origin_y = 0.0;
    {
      std::lock_guard<nav2_costmap_2d::Costmap2D::mutex_t> map_lock(*costmap_->getMutex());
      map_width = costmap_->getSizeInCellsX();
      map_height = costmap_->getSizeInCellsY();
      map_cell_count = map_width * map_height;
      map_cells.resize(map_cell_count);
      if (map_cell_count > 0) {
        std::memcpy(map_cells.data(), costmap_->getCharMap(), map_cell_count);
      }
      map_resolution = costmap_->getResolution();
      map_origin_x = costmap_->getOriginX();
      map_origin_y = costmap_->getOriginY();
    }
    if (map_cell_count == 0 || map_resolution <= 0.0 || footprint.empty()) {
      return;
    }
    // The MPPI controller holds the costmap mutex for the whole optimisation,
    // so this snapshot equals the live map Nav2's checker used to read.
    openflex_mppi_critics::CostGridView grid;
    grid.cells = map_cells.data();
    grid.size_x = static_cast<unsigned int>(map_width);
    grid.size_y = static_cast<unsigned int>(map_height);
    grid.origin_x = map_origin_x;
    grid.origin_y = map_origin_y;
    grid.resolution = map_resolution;
    lethal_index_.rebuild(map_cells.data(), map_width, map_height);
    collision_grid_ = grid;
    const double map_snapshot_index_ms = collect_diagnostics ?
      std::chrono::duration<double, std::milli>(
        std::chrono::steady_clock::now() - map_copy_start).count() : 0.0;
    if (!collision_outline_.assign(footprint)) {
      return;
    }
    const auto node = parent_.lock();
    const double vx_max = node->get_parameter(parent_name_ + ".vx_max").as_double();
    const double vx_min = node->get_parameter(parent_name_ + ".vx_min").as_double();
    const double vy_max = node->get_parameter(parent_name_ + ".vy_max").as_double();
    const double wz_max = node->get_parameter(parent_name_ + ".wz_max").as_double();
    const double dt = std::max(0.001f, data.model_dt);
    const size_t steps = std::min(data.state.cvx.shape()[1],
      static_cast<size_t>(std::max(1.0, std::ceil(horizon_ / dt))));
    const auto & q = data.state.pose.pose.orientation;
    const double initial_yaw = std::atan2(2 * (q.w * q.z + q.x * q.y),
      1 - 2 * (q.y * q.y + q.z * q.z));
    const size_t goal_index = data.path.x.size() > 0 ? data.path.x.size() - 1 : 0;
    const bool terminal = data.path.x.size() > 0 && std::hypot(
      data.state.pose.pose.position.x - data.path.x(goal_index),
      data.state.pose.pose.position.y - data.path.y(goal_index)) < terminal_distance_;
    // A final small correction may require completely different wheel
    // headings. Penalizing that necessary turn like cruise chatter creates
    // an equilibrium outside the goal. Collision scoring remains unchanged.
    const double steering_weight = terminal ? terminal_weight_ : weight_;
    const double start_x = data.state.pose.pose.position.x;
    const double start_y = data.state.pose.pose.position.y;
    const auto trajectory_start = std::chrono::steady_clock::now();
    struct SliceCounters
    {
      size_t simulated_steps{0};
      size_t broadphase_hits{0};
      size_t footprint_checks{0};
      size_t rectangle_checks{0};
      size_t rectangle_cell_checks{0};
      size_t footprint_collision_poses{0};
      size_t collision_trajectories{0};
    };
    const size_t sample_count = data.costs.size();
    // Capture on the scoring thread before launching the worker slices.
    const auto * execution = openflex_mppi_critics::execution::current();
    const bool projected = execution && execution->commands.size() == sample_count;
    std::vector<SliceCounters> slice_counters(pool_.threads());
    std::vector<double> trajectory_costs(collect_diagnostics ? sample_count : 0);
    // Every trajectory is scored independently and each slice writes only its
    // own samples, so the scores do not depend on the thread count.
    pool_.run(sample_count, [&](size_t begin, size_t end, size_t slice) {
      SliceCounters & counters = slice_counters[slice];
      for (size_t sample = begin; sample < end; ++sample) {
        auto angles = initial;
        auto commanded_angles = initial;
        auto previous = initial;
        auto wheel_speeds = initial_speeds;
        double x = start_x;
        double y = start_y;
        double yaw = initial_yaw;
        double cost = 0.0;
        bool trajectory_collided = false;
        // In the OpenFlex optimizer, test each candidate's bounded, filtered
        // output head (including shift=1), not raw step 0. The legacy path is
        // retained for use with upstream optimizers that supply no context.
        const ChassisSpeeds command = projected ? ChassisSpeeds{
          execution->commands[sample][0], execution->commands[sample][1],
          execution->commands[sample][2]} : ChassisSpeeds{
          std::clamp<double>(data.state.cvx(sample, 0), vx_min, vx_max),
          std::clamp<double>(data.state.cvy(sample, 0), -vy_max, vy_max),
          std::clamp<double>(data.state.cwz(sample, 0), -wz_max, wz_max)};
        // The first chassis command is held throughout this rollout. Its wheel
        // vectors are invariant; only the measured/predicted steering family
        // selection and actuator state evolve at each step.
        std::array<double, 4> requested_speeds{}, requested_angles{}, angular_weights{};
        std::array<std::array<double, 2>, 4> candidate_targets{};
        double peak_speed = 0.0;
        for (size_t i = 0; i < 4; ++i) {
          const double wx = command.vx - command.omega * positions[i].y;
          const double wy = command.vy + command.omega * positions[i].x;
          requested_speeds[i] = std::hypot(wx, wy);
          requested_angles[i] = std::atan2(wy, wx);
          angular_weights[i] = std::min(1.0, requested_speeds[i] / 0.15);
          peak_speed = std::max(peak_speed, requested_speeds[i]);
          candidate_targets[i] = steeringCandidateTargets(requested_angles[i]);
        }
        for (size_t t = 0; t < steps; ++t) {
          ++counters.simulated_steps;
          std::array<SwerveModuleState, 4> wheels{};
          std::array<double, 4> errors{};
          double worst = 0.0;
          double angular_work = 0.0;
          for (size_t i = 0; i < 4; ++i) {
            const double speed = requested_speeds[i];
            wheels[i] = speed < module_speed_deadband_
              ? SwerveModuleState{0.0, angles[i], 0.0}
              : selectSteeringFromTargets(
                candidate_targets[i], speed, angles[i], previous[i],
                -1.5708, 1.5708, steering_solution_switch_margin_);
            errors[i] = shortestAngularDistance(angles[i], wheels[i].angle);
            worst = std::max(worst, std::abs(errors[i]));
            angular_work += std::abs(errors[i]) * angular_weights[i];
          }
          // Match the controller: steering alignment scales drive continuously;
          // it does not gate all drive until a separate boolean latch is set.
          const double scale = peak_speed >= module_speed_deadband_
            ? alignedDriveScale(
              worst, steering_align_threshold_, steering_global_stop_threshold_,
              steering_global_slowdown_exponent_)
            : 0.0;
          std::array<double, 4> targets{};
          double largest_change = 0.0;
          for (size_t i = 0; i < 4; ++i) {
            targets[i] = wheels[i].speed * scale *
              (peak_speed > max_wheel_speed_ ? max_wheel_speed_ / peak_speed : 1.0);
            largest_change = std::max(largest_change, std::abs(targets[i] - wheel_speeds[i]));
          }
          const double slew = largest_change > 1e-9
            ? std::min(1.0, wheel_accel_limit_ * dt / largest_change) : 1.0;
          for (size_t i = 0; i < 4; ++i) {
            const double active_deadband =
              std::abs(wheels[i].speed) < low_speed_steering_deadband_speed_
              ? low_speed_steering_command_deadband_ : steering_command_deadband_;
            const double setpoint_delta =
              shortestAngularDistance(commanded_angles[i], wheels[i].angle);
            const double max_turn = steeringSetpointRate(
              wheels[i].speed, steering_setpoint_rate_min_,
              steering_setpoint_rate_per_speed_, steering_setpoint_rate_max_) * dt;
            // angles[i] and wheels[i].angle are unchanged since errors[i].
            const bool needs_alignment = std::abs(errors[i]) > steering_align_threshold_;
            if (std::abs(setpoint_delta) >= active_deadband || needs_alignment) {
              commanded_angles[i] = std::clamp(
                commanded_angles[i] + std::clamp(setpoint_delta, -max_turn, max_turn),
                -1.5708, 1.5708);
            }
            const double feedback_delta =
              shortestAngularDistance(angles[i], commanded_angles[i]);
            angles[i] = std::clamp(
              angles[i] + std::clamp(
                feedback_delta, -steering_setpoint_rate_max_ * dt,
                steering_setpoint_rate_max_ * dt), -1.5708, 1.5708);
            if (std::abs(wheels[i].speed) >= module_speed_deadband_ &&
              std::abs(shortestAngularDistance(angles[i], wheels[i].angle)) <=
              steering_align_threshold_)
            {
              previous[i] = wheels[i].angle;
            }
            wheels[i].angle = angles[i];
            wheel_speeds[i] += slew * (targets[i] - wheel_speeds[i]);
            wheels[i].speed = wheel_speeds[i];
          }
          const auto achieved = kinematics.toChassisSpeeds(wheels);
          const double mid_yaw = yaw + achieved.omega * dt * 0.5;
          x += (std::cos(mid_yaw) * achieved.vx - std::sin(mid_yaw) * achieved.vy) * dt;
          y += (std::sin(mid_yaw) * achieved.vx + std::cos(mid_yaw) * achieved.vy) * dt;
          yaw += achieved.omega * dt;
          const bool broadphase_blocked = possiblyBlocked(x, y, yaw);
          if (broadphase_blocked) {
            ++counters.broadphase_hits;
            ++counters.footprint_checks;
            if (filledOutlineBlocked(x, y, yaw, &counters.rectangle_cell_checks))
            {
              ++counters.footprint_collision_poses;
              ++counters.rectangle_checks;
              cost += collision_cost_;
              trajectory_collided = true;
              break;
            }
          }
          // Prefer effective nonzero motion, independently of the physical
          // deadband used above. This soft cost never clamps a micro-command.
          if (peak_speed > 1e-6 && peak_speed < preferred_module_speed_) {
            cost += deadband_violation_cost_weight_ * dt;
          }
          cost += steering_weight * angular_work * dt / 4.0;
        }
        data.costs(sample) += static_cast<float>(cost);
        counters.collision_trajectories += trajectory_collided ? 1U : 0U;
        if (collect_diagnostics) {
          trajectory_costs[sample] = cost;
        }
      }
    });
    if (collect_diagnostics) {
      SliceCounters total;
      for (const auto & counters : slice_counters) {
        total.simulated_steps += counters.simulated_steps;
        total.broadphase_hits += counters.broadphase_hits;
        total.footprint_checks += counters.footprint_checks;
        total.rectangle_checks += counters.rectangle_checks;
        total.rectangle_cell_checks += counters.rectangle_cell_checks;
        total.footprint_collision_poses += counters.footprint_collision_poses;
        total.collision_trajectories += counters.collision_trajectories;
      }
      publishScoreDiagnostics(
        trajectory_costs, total.simulated_steps, total.broadphase_hits, total.footprint_checks,
        total.rectangle_checks, total.rectangle_cell_checks, total.footprint_collision_poses,
        total.collision_trajectories, map_snapshot_index_ms, trajectory_start, score_start);
    }
  }

private:
  bool possiblyBlocked(double x, double y, double yaw) const
  {
    openflex_nav_core::PolygonCells r{
      static_cast<int>(collision_grid_.size_x), static_cast<int>(collision_grid_.size_y),
      collision_grid_.resolution, collision_grid_.origin_x, collision_grid_.origin_y,
      x, y, yaw, &collision_outline_};
    return !r.prepare() || lethal_index_.possiblyBlocked(r.left, r.bottom, r.right, r.top);
  }

  bool filledOutlineBlocked(
    double x, double y, double yaw, size_t * checked_cells = nullptr) const
  {
    return openflex_nav_core::polygonBlocked(
      {static_cast<int>(collision_grid_.size_x), static_cast<int>(collision_grid_.size_y),
        collision_grid_.resolution, collision_grid_.origin_x, collision_grid_.origin_y,
        x, y, yaw, &collision_outline_}, lethal_index_, collision_grid_.cells, false,
      checked_cells);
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

  void publishFeedbackStatus(
    double feedback_age, std::chrono::steady_clock::time_point score_start)
  {
    if (!diagnostic_publisher_ || !diagnostic_publisher_->is_activated()) {
      return;
    }
    diagnostic_msgs::msg::DiagnosticArray message;
    message.header.stamp = parent_.lock()->now();
    diagnostic_msgs::msg::DiagnosticStatus status;
    status.level = diagnostic_msgs::msg::DiagnosticStatus::WARN;
    status.name = "openflex_mppi_critics/SwerveFeasibilityCritic";
    status.hardware_id = parent_name_;
    status.message = "steering feedback unavailable or stale";
    addValue(status, "feedback_age_s", number(feedback_age));
    addValue(status, "feedback_timeout_s", number(feedback_timeout_));
    addValue(status, "score_time_ms", number(
      std::chrono::duration<double, std::milli>(
        std::chrono::steady_clock::now() - score_start).count()));
    message.status.push_back(std::move(status));
    diagnostic_publisher_->publish(message);
  }

  void publishScoreDiagnostics(
    const std::vector<double> & trajectory_costs, size_t simulated_steps,
    size_t broadphase_hits, size_t footprint_checks, size_t rectangle_checks,
    size_t rectangle_cell_checks, size_t footprint_collision_poses,
    size_t collision_trajectories, double map_snapshot_index_ms,
    std::chrono::steady_clock::time_point trajectory_start,
    std::chrono::steady_clock::time_point score_start)
  {
    if (!diagnostic_publisher_ || !diagnostic_publisher_->is_activated()) {
      return;
    }
    double score_sum = 0.0;
    double score_min = std::numeric_limits<double>::infinity();
    double score_max = 0.0;
    for (const double value : trajectory_costs) {
      score_sum += value;
      score_min = std::min(score_min, value);
      score_max = std::max(score_max, value);
    }
    const size_t trajectory_count = trajectory_costs.size();
    diagnostic_msgs::msg::DiagnosticArray message;
    message.header.stamp = parent_.lock()->now();
    diagnostic_msgs::msg::DiagnosticStatus status;
    status.name = "openflex_mppi_critics/SwerveFeasibilityCritic";
    status.hardware_id = parent_name_;
    status.level = trajectory_count > 0 && collision_trajectories == trajectory_count ?
      diagnostic_msgs::msg::DiagnosticStatus::WARN :
      diagnostic_msgs::msg::DiagnosticStatus::OK;
    status.message = status.level == diagnostic_msgs::msg::DiagnosticStatus::WARN ?
      "all sampled chassis trajectories hit lethal cost" :
      "swerve feasibility trajectories scored";
    addValue(status, "trajectory_count", std::to_string(trajectory_count));
    addValue(status, "collision_trajectories", std::to_string(collision_trajectories));
    addValue(status, "collision_fraction", number(
      trajectory_count == 0 ? 0.0 :
      static_cast<double>(collision_trajectories) / trajectory_count));
    addValue(status, "simulated_steps", std::to_string(simulated_steps));
    addValue(status, "broadphase_hits", std::to_string(broadphase_hits));
    addValue(status, "footprint_checks", std::to_string(footprint_checks));
    addValue(status, "rectangle_collision_checks", std::to_string(rectangle_checks));
    addValue(status, "rectangle_cell_checks", std::to_string(rectangle_cell_checks));
    addValue(status, "footprint_collision_poses", std::to_string(footprint_collision_poses));
    addValue(status, "critic_score_min", number(
      trajectory_count == 0 ? 0.0 : score_min));
    addValue(status, "critic_score_mean", number(
      trajectory_count == 0 ? 0.0 : score_sum / trajectory_count));
    addValue(status, "critic_score_max", number(score_max));
    addValue(status, "map_snapshot_index_ms", number(map_snapshot_index_ms));
    addValue(status, "trajectory_simulation_ms", number(
      std::chrono::duration<double, std::milli>(
        std::chrono::steady_clock::now() - trajectory_start).count()));
    addValue(status, "score_time_ms", number(
      std::chrono::duration<double, std::milli>(
        std::chrono::steady_clock::now() - score_start).count()));
    message.status.push_back(std::move(status));
    diagnostic_publisher_->publish(message);
  }

  double weight_{4.0}, terminal_weight_{0.1}, terminal_distance_{0.5};
  openflex_mppi_critics::LethalGridIndex lethal_index_;
  double horizon_{0.6}, feedback_timeout_{0.5}, collision_cost_{10000.0};
  double half_wheelbase_{0.21}, half_track_{0.2735}, wheel_radius_{0.075};
  double steering_align_threshold_{0.20};
  double steering_global_stop_threshold_{0.80};
  double steering_global_slowdown_exponent_{1.5};
  double preferred_module_speed_{0.04};
  openflex_mppi_critics::CostGridView collision_grid_;
  openflex_nav_core::FootprintPolygon collision_outline_;
  double module_speed_deadband_{0.02};
  double steering_setpoint_rate_min_{1.5};
  double steering_setpoint_rate_per_speed_{6.0};
  double steering_setpoint_rate_max_{4.0};
  double steering_command_deadband_{0.02};
  double low_speed_steering_command_deadband_{0.02};
  double low_speed_steering_deadband_speed_{0.16};
  double steering_solution_switch_margin_{0.22};
  double max_wheel_speed_{1.2};
  double wheel_accel_limit_{1.0};
  double deadband_violation_cost_weight_{300.0};
  int num_threads_{4};
  openflex_mppi_critics::ParallelFor pool_;
  double feedback_at_{-1e9};
  rclcpp_lifecycle::LifecyclePublisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr
  diagnostic_publisher_;
  std::chrono::steady_clock::time_point last_diagnostic_publish_{};
  std::array<double, 4> actual_{};
  std::array<double, 4> speeds_{};
  std::mutex mutex_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr subscription_;
};
}  // namespace mppi::critics
PLUGINLIB_EXPORT_CLASS(mppi::critics::SwerveFeasibilityCritic, mppi::critics::CriticFunction)
