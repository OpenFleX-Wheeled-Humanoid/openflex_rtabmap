#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <exception>
#include <functional>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <vector>

#include "openflex_nav_core/motion_cost.hpp"
#include "behaviortree_cpp_v3/action_node.h"
#include "behaviortree_cpp_v3/bt_factory.h"
#include "behaviortree_cpp_v3/decorator_node.h"
#include "openflex_nav_bt_plugins/stable_costmap_change.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "nav2_msgs/msg/costmap.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "nav_msgs/msg/path.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/string.hpp"
#include "std_srvs/srv/trigger.hpp"

namespace openflex_nav_bt_plugins
{

namespace
{
constexpr char kAcceptedGlobalPathTopic[] = "/rtabmap/accepted_global_path";

rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr acceptedPathPublisher(
  const rclcpp::Node::SharedPtr & node)
{
  static std::mutex mutex;
  static std::weak_ptr<rclcpp::Publisher<nav_msgs::msg::Path>> weak_publisher;
  std::lock_guard<std::mutex> lock(mutex);
  auto publisher = weak_publisher.lock();
  if (!publisher) {
    publisher = node->create_publisher<nav_msgs::msg::Path>(
      kAcceptedGlobalPathTopic, rclcpp::QoS(1).transient_local());
    weak_publisher = publisher;
  }
  return publisher;
}
}

struct RecoveryEventState
{
  std::mutex mutex;
  bool pending{false};
  bool episode_active{false};
  std::string reason;
  std::chrono::steady_clock::time_point suppress_until{};
};

void clearRecoveryEpisode(const std::shared_ptr<RecoveryEventState> & state)
{
  std::lock_guard<std::mutex> lock(state->mutex);
  state->pending = false;
  state->episode_active = false;
  state->reason.clear();
  state->suppress_until = std::chrono::steady_clock::now() +
    std::chrono::milliseconds(500);
}

std::shared_ptr<RecoveryEventState> recoveryEventState(
  const BT::NodeConfiguration & config)
{
  try {
    return config.blackboard->get<std::shared_ptr<RecoveryEventState>>(
      "navigation_recovery_event_state");
  } catch (const std::exception &) {
    auto state = std::make_shared<RecoveryEventState>();
    config.blackboard->set("navigation_recovery_event_state", state);
    return state;
  }
}

bool isRecoveryEvent(const std::string & reason)
{
  return reason == "collision_approach" || reason == "local_costmap_blocked" ||
         reason == "slow_progress" || reason == "path_deviation_replan" ||
         reason == "rejoin_blocked" || reason == "global_plan_failed";
}

class NavigationRecoveryEventPending : public BT::ConditionNode
{
public:
  NavigationRecoveryEventPending(
    const std::string & name, const BT::NodeConfiguration & config)
  : BT::ConditionNode(name, config), state_(recoveryEventState(config))
  {
    node_ = config.blackboard->get<rclcpp::Node::SharedPtr>("node");
    callback_group_ = node_->create_callback_group(
      rclcpp::CallbackGroupType::MutuallyExclusive, false);
    executor_.add_callback_group(callback_group_, node_->get_node_base_interface());
    rclcpp::SubscriptionOptions options;
    options.callback_group = callback_group_;
    subscription_ = node_->create_subscription<std_msgs::msg::String>(
      "/rtabmap/navigation_replan_event", rclcpp::QoS(10),
      [state = state_](const std_msgs::msg::String::SharedPtr message) {
        if (!isRecoveryEvent(message->data)) {
          return;
        }
        std::lock_guard<std::mutex> lock(state->mutex);
        const auto now = std::chrono::steady_clock::now();
        if (state->pending || now < state->suppress_until || state->episode_active) {
          return;
        }
        state->pending = true;
        state->episode_active = true;
        state->reason = message->data;
      }, options);
    clear_subscription_ = node_->create_subscription<std_msgs::msg::Bool>(
      "/rtabmap/navigation_recovery_episode_clear",
      rclcpp::QoS(1).transient_local(),
      [state = state_](const std_msgs::msg::Bool::SharedPtr message) {
        if (message->data) {
          clearRecoveryEpisode(state);
        }
      }, options);
  }

  static BT::PortsList providedPorts() {return {};}

  BT::NodeStatus tick() override
  {
    executor_.spin_some();
    std::lock_guard<std::mutex> lock(state_->mutex);
    return state_->pending ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
  }

private:
  rclcpp::Node::SharedPtr node_;
  rclcpp::CallbackGroup::SharedPtr callback_group_;
  rclcpp::executors::SingleThreadedExecutor executor_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr subscription_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr clear_subscription_;
  std::shared_ptr<RecoveryEventState> state_;
};

class NavigationRecoveryEventAbsent : public BT::ConditionNode
{
public:
  NavigationRecoveryEventAbsent(
    const std::string & name, const BT::NodeConfiguration & config)
  : BT::ConditionNode(name, config), state_(recoveryEventState(config))
  {
  }

  static BT::PortsList providedPorts() {return {};}

  BT::NodeStatus tick() override
  {
    std::lock_guard<std::mutex> lock(state_->mutex);
    return state_->pending ? BT::NodeStatus::FAILURE : BT::NodeStatus::SUCCESS;
  }

private:
  std::shared_ptr<RecoveryEventState> state_;
};

class NavigationPathAvailable : public BT::ConditionNode
{
public:
  NavigationPathAvailable(
    const std::string & name, const BT::NodeConfiguration & config)
  : BT::ConditionNode(name, config)
  {
  }

  static BT::PortsList providedPorts()
  {
    return {BT::InputPort<nav_msgs::msg::Path>("path")};
  }

  BT::NodeStatus tick() override
  {
    const auto path = getInput<nav_msgs::msg::Path>("path");
    if (!path) {
      throw BT::RuntimeError("NavigationPathAvailable requires path");
    }
    // Smac legitimately returns one pose when start and goal share a cell.
    // The controller must still finish the requested position and goal yaw.
    return !path.value().poses.empty() ?
           BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
  }
};

class RunLocalEscape : public BT::StatefulActionNode
{
public:
  RunLocalEscape(const std::string & name, const BT::NodeConfiguration & config)
  : BT::StatefulActionNode(name, config)
  {
    node_ = config.blackboard->get<rclcpp::Node::SharedPtr>("node");
    const auto retry_period = getInput<double>("retry_period");
    if (retry_period) {
      retry_period_ = std::max(0.25, retry_period.value());
    }
    callback_group_ = node_->create_callback_group(
      rclcpp::CallbackGroupType::MutuallyExclusive, false);
    executor_.add_callback_group(callback_group_, node_->get_node_base_interface());
    rclcpp::SubscriptionOptions options;
    options.callback_group = callback_group_;
    status_subscription_ = node_->create_subscription<std_msgs::msg::String>(
      "/rtabmap/navigation_local_escape_state",
      rclcpp::QoS(10).transient_local(),
      [this](const std_msgs::msg::String::SharedPtr message) {
        escape_status_ = message->data;
        if (message->data == "running") {
          saw_running_status_ = true;
        }
      }, options);
    start_client_ = node_->create_client<std_srvs::srv::Trigger>(
      "/rtabmap/navigation_heading_gate/start_local_escape",
      rmw_qos_profile_services_default, callback_group_);
    cancel_client_ = node_->create_client<std_srvs::srv::Trigger>(
      "/rtabmap/navigation_heading_gate/cancel_local_escape",
      rmw_qos_profile_services_default, callback_group_);
  }

  static BT::PortsList providedPorts()
  {
    return {BT::InputPort<double>("retry_period", 5.0,
                                  "Retry a safe escape after this wait")};
  }

  BT::NodeStatus onStart() override
  {
    executor_.spin_some();
    escape_status_.clear();
    started_ = false;
    saw_running_status_ = false;
    request_pending_ = false;
    response_ready_ = false;
    next_request_ = std::chrono::steady_clock::now();
    // The heading-gate node is optional in the current navigation launch.
    // Returning FAILURE when its service is absent lets the recovery
    // fallback clear and replan immediately.  Leaving this action RUNNING
    // while waiting for a service that is not launched deadlocks the BT after
    // the planner reports a failure.
    if (!start_client_->service_is_ready()) {
      RCLCPP_WARN(node_->get_logger(),
        "Bounded local escape service is unavailable; falling back to global replan");
      return BT::NodeStatus::FAILURE;
    }
    sendStartRequest();
    return BT::NodeStatus::RUNNING;
  }

  BT::NodeStatus onRunning() override
  {
    executor_.spin_some();
    const auto now = std::chrono::steady_clock::now();
    if (started_ && saw_running_status_ && escape_status_ == "succeeded") {
      RCLCPP_INFO(node_->get_logger(), "Bounded local escape completed; validating route rejoin");
      return BT::NodeStatus::SUCCESS;
    }
    if (started_ && saw_running_status_ &&
      (escape_status_.rfind("failed:", 0U) == 0U || escape_status_ == "cancelled"))
    {
      RCLCPP_WARN(node_->get_logger(), "Bounded local escape stopped: %s",
        escape_status_.c_str());
      return BT::NodeStatus::FAILURE;
    }

    if (response_ready_) {
      response_ready_ = false;
      if (response_success_) {
        started_ = true;
        next_request_ = std::chrono::steady_clock::time_point::max();
        RCLCPP_INFO(node_->get_logger(), "Behavior Tree started bounded local escape");
      } else {
        // A failed escape is a recovery result, not a reason to keep the
        // NavigateToPose action in RUNNING forever.  The parent Fallback
        // proceeds to the official costmap clear and GridBased replan.
        RCLCPP_WARN(node_->get_logger(),
          "Local escape unavailable (%s); falling back to global replan",
          response_message_.c_str());
        return BT::NodeStatus::FAILURE;
      }
    }

    if (!started_ && !request_pending_ && now >= next_request_) {
      sendStartRequest();
    }
    return BT::NodeStatus::RUNNING;
  }

  void onHalted() override
  {
    if (cancel_client_->service_is_ready()) {
      cancel_client_->async_send_request(std::make_shared<std_srvs::srv::Trigger::Request>());
    }
    request_pending_ = false;
    response_ready_ = false;
    started_ = false;
  }

private:
  void sendStartRequest()
  {
    if (!start_client_->service_is_ready()) {
      next_request_ = std::chrono::steady_clock::now() + std::chrono::milliseconds(500);
      return;
    }
    request_pending_ = true;
    start_client_->async_send_request(
      std::make_shared<std_srvs::srv::Trigger::Request>(),
      [this](rclcpp::Client<std_srvs::srv::Trigger>::SharedFuture future) {
        const auto response = future.get();
        response_success_ = response->success;
        response_message_ = response->message;
        response_ready_ = true;
        request_pending_ = false;
      });
  }

  rclcpp::Node::SharedPtr node_;
  rclcpp::CallbackGroup::SharedPtr callback_group_;
  rclcpp::executors::SingleThreadedExecutor executor_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr status_subscription_;
  rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr start_client_;
  rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr cancel_client_;
  std::chrono::steady_clock::time_point next_request_{};
  double retry_period_{5.0};
  std::string escape_status_;
  std::string response_message_;
  bool request_pending_{false};
  bool response_ready_{false};
  bool response_success_{false};
  bool started_{false};
  bool saw_running_status_{false};
};

class SignalNavigationReplan : public BT::SyncActionNode
{
public:
  SignalNavigationReplan(const std::string & name, const BT::NodeConfiguration & config)
  : BT::SyncActionNode(name, config)
  {
    node_ = config.blackboard->get<rclcpp::Node::SharedPtr>("node");
    publisher_ = node_->create_publisher<std_msgs::msg::Bool>(
      "/rtabmap/replan_from_current_pose", rclcpp::QoS(10));
  }

  static BT::PortsList providedPorts() {return {};}

  BT::NodeStatus tick() override
  {
    RCLCPP_INFO(node_->get_logger(), "Behavior Tree requested global replan from current pose");
    std_msgs::msg::Bool message;
    message.data = true;
    publisher_->publish(message);
    return BT::NodeStatus::SUCCESS;
  }

private:
  rclcpp::Node::SharedPtr node_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr publisher_;
};

class FinishNavigationRecovery : public BT::SyncActionNode
{
public:
  FinishNavigationRecovery(const std::string & name, const BT::NodeConfiguration & config)
  : BT::SyncActionNode(name, config), state_(recoveryEventState(config))
  {
    auto node = config.blackboard->get<rclcpp::Node::SharedPtr>("node");
    route_publisher_ = node->create_publisher<std_msgs::msg::Bool>(
      "/rtabmap/navigation_route_available", rclcpp::QoS(1).transient_local());
  }

  static BT::PortsList providedPorts()
  {
    return {BT::InputPort<nav_msgs::msg::Path>("path")};
  }

  BT::NodeStatus tick() override
  {
    const auto path = getInput<nav_msgs::msg::Path>("path");
    if (!path || path.value().poses.empty()) {
      return BT::NodeStatus::FAILURE;
    }
    // Explicitly acknowledge this validated handoff, even if its state did
    // not change, so the gate can resume without a spurious progress timeout.
    std_msgs::msg::Bool available;
    available.data = true;
    route_publisher_->publish(available);
    clearRecoveryEpisode(state_);
    return BT::NodeStatus::SUCCESS;
  }

private:
  std::shared_ptr<RecoveryEventState> state_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr route_publisher_;
};

class ClearPath : public BT::SyncActionNode
{
public:
  ClearPath(const std::string & name, const BT::NodeConfiguration & config)
  : BT::SyncActionNode(name, config) {}

  static BT::PortsList providedPorts()
  {
    return {BT::OutputPort<nav_msgs::msg::Path>("path")};
  }

  BT::NodeStatus tick() override
  {
    setOutput("path", nav_msgs::msg::Path{});
    return BT::NodeStatus::SUCCESS;
  }
};

class CommitPathCandidate : public BT::SyncActionNode
{
public:
  CommitPathCandidate(const std::string & name, const BT::NodeConfiguration & config)
  : BT::SyncActionNode(name, config) {}

  static BT::PortsList providedPorts()
  {
    return {
      BT::InputPort<nav_msgs::msg::Path>("candidate_path"),
      BT::OutputPort<nav_msgs::msg::Path>("path")
    };
  }

  BT::NodeStatus tick() override
  {
    const auto candidate = getInput<nav_msgs::msg::Path>("candidate_path");
    if (!candidate || candidate.value().poses.empty()) {
      return BT::NodeStatus::FAILURE;
    }
    setOutput("path", candidate.value());
    return BT::NodeStatus::SUCCESS;
  }
};

class DisplayFollowedPath : public BT::DecoratorNode
{
public:
  DisplayFollowedPath(const std::string & name, const BT::NodeConfiguration & config)
  : BT::DecoratorNode(name, config),
    publisher_(acceptedPathPublisher(config.blackboard->get<rclcpp::Node::SharedPtr>("node"))) {}

  static BT::PortsList providedPorts()
  {
    return {BT::InputPort<nav_msgs::msg::Path>("path")};
  }

  BT::NodeStatus tick() override
  {
    const auto status = child_node_->executeTick();
    if (status == BT::NodeStatus::RUNNING) {
      const auto path = getInput<nav_msgs::msg::Path>("path");
      if (path && !path.value().poses.empty()) {
        if (!displayed_ || *displayed_ != path.value()) {
          displayed_ = path.value();
          publisher_->publish(*displayed_);
        }
        return status;
      }
    }
    clearDisplay();
    return status;
  }

  void halt() override
  {
    clearDisplay();
    BT::DecoratorNode::halt();
  }

private:
  void clearDisplay()
  {
    if (displayed_) {
      nav_msgs::msg::Path empty;
      // RViz still transforms an empty Path before it redraws the display.
      empty.header.frame_id = displayed_->header.frame_id;
      publisher_->publish(empty);
      displayed_.reset();
    }
  }

  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr publisher_;
  std::optional<nav_msgs::msg::Path> displayed_;
};

// Whether a fresh route is enough cheaper to be worth abandoning the one being driven.
// Without this margin, every small costmap change swaps routes and the robot hesitates.
class PathMuchBetter : public BT::ConditionNode
{
public:
  PathMuchBetter(const std::string & name, const BT::NodeConfiguration & config)
  : BT::ConditionNode(name, config) {}

  static BT::PortsList providedPorts()
  {
    return {
      BT::InputPort<nav_msgs::msg::Path>("current_path"),
      BT::InputPort<nav_msgs::msg::Path>("candidate_path"),
      BT::InputPort<double>("min_improvement", 0.15, "Fraction of the current route's time")
    };
  }

  BT::NodeStatus tick() override
  {
    const auto current = getInput<nav_msgs::msg::Path>("current_path");
    const auto candidate = getInput<nav_msgs::msg::Path>("candidate_path");
    if (!current || !candidate || current.value().poses.empty() || candidate.value().poses.empty()) {
      return BT::NodeStatus::FAILURE;
    }
    const double margin = getInput<double>("min_improvement").value_or(0.15);
    return routeTime(candidate.value()) < (1.0 - margin) * routeTime(current.value()) ?
           BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
  }

private:
  static double routeTime(const nav_msgs::msg::Path & path)
  {
    std::vector<openflex_nav_core::Pose2> poses;
    poses.reserve(path.poses.size());
    for (const auto & stamped : path.poses) {
      const auto & q = stamped.pose.orientation;
      poses.push_back({
        stamped.pose.position.x, stamped.pose.position.y,
        std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))});
    }
    return openflex_nav_core::pathCost(poses, {}, openflex_nav_core::MotionCostParams{}).total();
  }
};

class AnnotatePathHeadings : public BT::SyncActionNode
{
public:
  AnnotatePathHeadings(const std::string & name, const BT::NodeConfiguration & config)
  : BT::SyncActionNode(name, config)
  {
  }

  static BT::PortsList providedPorts()
  {
    return {
      BT::InputPort<nav_msgs::msg::Path>("input_path"),
      BT::OutputPort<nav_msgs::msg::Path>("output_path"),
      BT::InputPort<nav_msgs::msg::Path>("final_orientation_path"),
      BT::InputPort<double>("heading_lookahead_distance", 0.35,
                            "Arc length used to average grid-step headings")
    };
  }

  BT::NodeStatus tick() override
  {
    const auto input = getInput<nav_msgs::msg::Path>("input_path");
    if (!input) {
      throw BT::RuntimeError("AnnotatePathHeadings requires input_path");
    }
    const auto final_orientation = getInput<nav_msgs::msg::Path>("final_orientation_path");
    if (!final_orientation) {
      throw BT::RuntimeError("AnnotatePathHeadings requires final_orientation_path");
    }

    auto path = input.value();
    if (path.poses.size() < 2U) {
      if (final_orientation && !final_orientation.value().poses.empty() && !path.poses.empty()) {
        path.poses.back().pose.orientation = final_orientation.value().poses.back().pose.orientation;
      }
      setOutput("output_path", path);
      return BT::NodeStatus::SUCCESS;
    }

    const auto configured = getInput<double>("heading_lookahead_distance");
    const double lookahead = std::max(0.001, configured.value());
    // Preserve the planner's terminal yaw after recomputing tangents for the
    // smoothed geometry.
    for (std::size_t index = 0; index + 1U < path.poses.size(); ++index) {
      const auto & current = path.poses[index].pose.position;
      double target_x = current.x, target_y = current.y;
      double remaining = lookahead;
      // A* on a 0.10 m grid alternates axial and diagonal steps even along
      // a straight corridor. Scoring each immediate step as the body yaw
      // asks MPPI to swing 45 degrees every cell. Average over a fixed arc
      // length, without changing any collision-checked path coordinates.
      for (std::size_t reference = index + 1U; reference < path.poses.size(); ++reference) {
        const auto & previous = path.poses[reference - 1U].pose.position;
        const auto & candidate = path.poses[reference].pose.position;
        const double segment = std::hypot(candidate.x - previous.x, candidate.y - previous.y);
        if (segment < 1e-6) {
          continue;
        }
        const double ratio = std::min(1.0, remaining / segment);
        target_x = previous.x + ratio * (candidate.x - previous.x);
        target_y = previous.y + ratio * (candidate.y - previous.y);
        remaining -= segment;
        if (remaining <= 0.0) {
          break;
        }
      }
      double dx = target_x - current.x, dy = target_y - current.y;
      if (std::hypot(dx, dy) < 1e-4) {
        for (std::size_t reference = index; reference > 0U; --reference) {
          const auto & previous = path.poses[reference - 1U].pose.position;
          dx = current.x - previous.x;
          dy = current.y - previous.y;
          if (std::hypot(dx, dy) > 1e-4) {
            break;
          }
        }
      }
      if (std::hypot(dx, dy) < 1e-4) {
        continue;
      }
      const double yaw = std::atan2(dy, dx);
      auto & orientation = path.poses[index].pose.orientation;
      orientation.x = 0.0;
      orientation.y = 0.0;
      orientation.z = std::sin(yaw * 0.5);
      orientation.w = std::cos(yaw * 0.5);
    }

    if (final_orientation && !final_orientation.value().poses.empty()) {
      path.poses.back().pose.orientation = final_orientation.value().poses.back().pose.orientation;
    }

    setOutput("output_path", path);
    return BT::NodeStatus::SUCCESS;
  }
};

// The active navigation tree validates through the goal pose so a new
// obstacle near the endpoint can invalidate the accepted route as well.
class TrimPathForValidity : public BT::SyncActionNode
{
public:
  TrimPathForValidity(const std::string & name, const BT::NodeConfiguration & config)
  : BT::SyncActionNode(name, config)
  {
  }

  static BT::PortsList providedPorts()
  {
    return {
      BT::InputPort<nav_msgs::msg::Path>("input_path"),
      BT::InputPort<double>(
        "terminal_exclusion_distance", 0.0,
        "Optional path length excluded near the goal during validity checks"),
      BT::InputPort<double>(
        "start_exclusion_distance", 0.0,
        "Optional path length excluded at the start during validity checks: a "
        "robot parked against an obstacle may already touch it there, which "
        "the planner and controller handle with their start-overlap allowance"),
      BT::OutputPort<nav_msgs::msg::Path>("output_path")
    };
  }

  BT::NodeStatus tick() override
  {
    const auto input = getInput<nav_msgs::msg::Path>("input_path");
    if (!input) {
      throw BT::RuntimeError("TrimPathForValidity requires input_path");
    }
    auto path = input.value();
    const auto start_configured = getInput<double>("start_exclusion_distance");
    const double start_excluded =
      start_configured ? std::max(0.0, start_configured.value()) : 0.0;
    if (start_excluded > 0.0 && path.poses.size() >= 2U) {
      const auto & first = path.poses.front().pose.position;
      std::size_t keep_from = 0U;
      while (keep_from + 1U < path.poses.size() &&
        std::hypot(path.poses[keep_from].pose.position.x - first.x,
        path.poses[keep_from].pose.position.y - first.y) < start_excluded)
      {
        ++keep_from;
      }
      path.poses.erase(
        path.poses.begin(), path.poses.begin() + static_cast<std::ptrdiff_t>(keep_from));
    }
    const auto configured = getInput<double>("terminal_exclusion_distance");
    const double excluded = configured ? std::max(0.0, configured.value()) : 0.0;
    if (path.poses.size() < 2U || excluded <= 0.0) {
      setOutput("output_path", path);
      return BT::NodeStatus::SUCCESS;
    }

    double remaining = 0.0;
    bool trimmed = false;
    for (std::size_t index = path.poses.size() - 1U; index > 0U; --index) {
      const auto & newer = path.poses[index].pose.position;
      const auto & older = path.poses[index - 1U].pose.position;
      remaining += std::hypot(newer.x - older.x, newer.y - older.y);
      if (remaining >= excluded) {
        path.poses.resize(index);
        trimmed = true;
        break;
      }
    }
    if (!trimmed) {
      path.poses.resize(1U);
    }
    setOutput("output_path", path);
    return BT::NodeStatus::SUCCESS;
  }
};

class DebouncePathInvalid : public BT::DecoratorNode
{
public:
  DebouncePathInvalid(const std::string & name, const BT::NodeConfiguration & config)
  : BT::DecoratorNode(name, config)
  {
  }

  static BT::PortsList providedPorts()
  {
    return {
      BT::InputPort<int>("required_failures", 2, "Consecutive invalid checks"),
      BT::InputPort<nav_msgs::msg::Path>("path", "Current path"),
      BT::InputPort<bool>("hold_on_pending", false,
        "Return RUNNING until invalidity is confirmed")
    };
  }

  BT::NodeStatus tick() override
  {
    const auto status = child_node_->executeTick();
    if (status == BT::NodeStatus::SUCCESS) {
      failures_ = 0;
      return BT::NodeStatus::SUCCESS;
    }
    if (status == BT::NodeStatus::RUNNING) {
      return status;
    }
    const auto path = getInput<nav_msgs::msg::Path>("path");
    if (path && path.value().poses.empty()) {
      failures_ = 0;
      return BT::NodeStatus::FAILURE;
    }

    int required = 2;
    const auto configured = getInput<int>("required_failures");
    if (configured) {
      required = configured.value();
    }
    required = std::max(1, required);
    ++failures_;
    if (failures_ >= required) {
      return BT::NodeStatus::FAILURE;
    }
    const auto hold = getInput<bool>("hold_on_pending");
    return hold && hold.value() ? BT::NodeStatus::RUNNING : BT::NodeStatus::SUCCESS;
  }

  void halt() override
  {
    failures_ = 0;
    BT::DecoratorNode::halt();
  }

private:
  int failures_{0};
};

// An accepted RTAB-Map correction moves the map-frame interpretation of every
// odom-frame live obstacle while map->odom is converging. Let MPPI continue
// tracking, but defer the global IsPathValid service until that correction has
// settled. Collision Monitor and the local footprint guard remain active.
class DeferPathValidationDuringCorrection : public BT::DecoratorNode
{
public:
  DeferPathValidationDuringCorrection(const std::string & name,
    const BT::NodeConfiguration & config)
  : BT::DecoratorNode(name, config)
  {
    node_ = config.blackboard->get<rclcpp::Node::SharedPtr>("node");
    callback_group_ = node_->create_callback_group(
      rclcpp::CallbackGroupType::MutuallyExclusive, false);
    executor_.add_callback_group(callback_group_, node_->get_node_base_interface());
    rclcpp::SubscriptionOptions options;
    options.callback_group = callback_group_;
    subscription_ = node_->create_subscription<std_msgs::msg::Bool>(
      "/rtabmap/localization_correction_active", rclcpp::QoS(10),
      [this](const std_msgs::msg::Bool::SharedPtr message) {correction_active_ = message->data;},
      options);
  }

  static BT::PortsList providedPorts() {return {};}

  BT::NodeStatus tick() override
  {
    executor_.spin_some();
    if (correction_active_) {
      return BT::NodeStatus::SUCCESS;
    }
    return child_node_->executeTick();
  }

  void halt() override
  {
    BT::DecoratorNode::halt();
  }

private:
  rclcpp::Node::SharedPtr node_;
  rclcpp::CallbackGroup::SharedPtr callback_group_;
  rclcpp::executors::SingleThreadedExecutor executor_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr subscription_;
  bool correction_active_{false};
};

// Keep NavigateToPose active when ComputePathToPose cannot produce a route.
// A later planner retry uses the current pose and the same blackboard goal.
class HoldAndReplan : public BT::DecoratorNode
{
public:
  HoldAndReplan(const std::string & name, const BT::NodeConfiguration & config)
  : BT::DecoratorNode(name, config)
  {
    node_ = config.blackboard->get<rclcpp::Node::SharedPtr>("node");
    route_publisher_ = node_->create_publisher<std_msgs::msg::Bool>(
      "/rtabmap/navigation_route_available", rclcpp::QoS(1).transient_local());
    replan_event_publisher_ = node_->create_publisher<std_msgs::msg::String>(
      "/rtabmap/navigation_replan_event", rclcpp::QoS(10));
    costmap_callback_group_ = node_->create_callback_group(
      rclcpp::CallbackGroupType::MutuallyExclusive, false);
    costmap_executor_.add_callback_group(
      costmap_callback_group_, node_->get_node_base_interface());
    rclcpp::SubscriptionOptions options;
    options.callback_group = costmap_callback_group_;
    costmap_subscription_ = node_->create_subscription<nav2_msgs::msg::Costmap>(
      "/global_costmap/costmap_raw", rclcpp::QoS(1),
      [this](const nav2_msgs::msg::Costmap::SharedPtr message) {
        observeCostmap(*message);
      }, options);
    const auto configured = getInput<double>("retry_period");
    if (configured) {
      retry_period_ = std::max(0.25, configured.value());
    }
    const auto publish_route = getInput<bool>("publish_route_available");
    if (publish_route) {
      publish_route_available_ = publish_route.value();
    }
  }

  static BT::PortsList providedPorts()
  {
    return {
      BT::InputPort<geometry_msgs::msg::PoseStamped>("goal"),
      BT::InputPort<nav_msgs::msg::Path>("path"),
      BT::InputPort<double>("retry_period"),
      BT::InputPort<bool>("publish_route_available", true, "Publish route availability")
    };
  }

  BT::NodeStatus tick() override
  {
    costmap_executor_.spin_some();
    const auto now = std::chrono::steady_clock::now();
    const auto goal = getInput<geometry_msgs::msg::PoseStamped>("goal");
    if (goal) {
      if (have_goal_ && !sameGoal(last_goal_, goal.value())) {
        haltChild();
        config().blackboard->set("path", nav_msgs::msg::Path{});
        holding_ = false;
        next_retry_ = now;
        costmap_changed_since_failure_ = false;
        costmap_change_detector_.reset();
        last_retry_ = {};
        publishRouteAvailable(false);
      }
      last_goal_ = goal.value();
      have_goal_ = true;
    }

    if (holding_) {
      const bool costmap_retry_ready = costmap_changed_since_failure_ &&
        (last_retry_ == std::chrono::steady_clock::time_point{} ||
        now - last_retry_ >= min_retry_interval_);
      if (now < next_retry_ && !costmap_retry_ready) {
        return BT::NodeStatus::RUNNING;
      }
      RCLCPP_INFO(node_->get_logger(), "Retrying global plan after a blocked route (%s)",
        costmap_retry_ready ? "stable costmap change" : "retry period elapsed");
      holding_ = false;
      costmap_changed_since_failure_ = false;
      costmap_change_detector_.reset();
      last_retry_ = now;
    }

    const auto status = child_node_->executeTick();
    if (status == BT::NodeStatus::RUNNING) {
      holding_ = false;
      publishRouteAvailable(pathAvailable());
      return status;
    }
    if (status == BT::NodeStatus::SUCCESS) {
      holding_ = false;
      publishRouteAvailable(pathAvailable());
      return status;
    }

    haltChild();
    config().blackboard->set("path", nav_msgs::msg::Path{});
    holding_ = true;
    last_retry_ = now;
    costmap_changed_since_failure_ = false;
    costmap_change_detector_.setBaseline(
      latest_costmap_, latest_costmap_width_, latest_costmap_height_,
      latest_costmap_resolution_);
    next_retry_ = now + std::chrono::duration_cast<std::chrono::steady_clock::duration>(
      std::chrono::duration<double>(retry_period_));
    RCLCPP_WARN(node_->get_logger(),
      "Global plan failed; holding navigation for up to %.1f s or a stable costmap change",
      retry_period_);
    // Keep the NavigateToPose action alive and give the recovery subtree a
    // chance to run the bounded local escape, even when there is no valid
    // path object left to follow. The original goal remains on the blackboard
    // and will be retried after the escape or costmap update.
    std_msgs::msg::String event;
    event.data = "global_plan_failed";
    replan_event_publisher_->publish(event);
    publishRouteAvailable(false);
    return BT::NodeStatus::RUNNING;
  }

  void halt() override
  {
    holding_ = false;
    have_goal_ = false;
    costmap_changed_since_failure_ = false;
    costmap_change_detector_.reset();
    last_retry_ = {};
    publishRouteAvailable(true);
    BT::DecoratorNode::halt();
  }

private:
  bool pathAvailable() const
  {
    const auto path = getInput<nav_msgs::msg::Path>("path");
    return path && !path.value().poses.empty();
  }

  void observeCostmap(const nav2_msgs::msg::Costmap & message)
  {
    if (holding_) {
      costmap_changed_since_failure_ = costmap_change_detector_.observe(
        message.data, message.metadata.size_x, message.metadata.size_y,
        message.metadata.resolution);
    }
    latest_costmap_ = message.data;
    latest_costmap_width_ = message.metadata.size_x;
    latest_costmap_height_ = message.metadata.size_y;
    latest_costmap_resolution_ = message.metadata.resolution;
  }

  static bool sameGoal(
    const geometry_msgs::msg::PoseStamped & lhs,
    const geometry_msgs::msg::PoseStamped & rhs)
  {
    return lhs.header.frame_id == rhs.header.frame_id &&
           lhs.header.stamp.sec == rhs.header.stamp.sec &&
           lhs.header.stamp.nanosec == rhs.header.stamp.nanosec &&
           std::abs(lhs.pose.position.x - rhs.pose.position.x) < 1e-6 &&
           std::abs(lhs.pose.position.y - rhs.pose.position.y) < 1e-6 &&
           std::abs(lhs.pose.position.z - rhs.pose.position.z) < 1e-6 &&
           std::abs(lhs.pose.orientation.x - rhs.pose.orientation.x) < 1e-6 &&
           std::abs(lhs.pose.orientation.y - rhs.pose.orientation.y) < 1e-6 &&
           std::abs(lhs.pose.orientation.z - rhs.pose.orientation.z) < 1e-6 &&
           std::abs(lhs.pose.orientation.w - rhs.pose.orientation.w) < 1e-6;
  }

  void publishRouteAvailable(bool available, bool force = false)
  {
    if (!publish_route_available_) {
      return;
    }
    if (!force && have_published_route_state_ && last_route_available_ == available) {
      return;
    }
    std_msgs::msg::Bool message;
    message.data = available;
    route_publisher_->publish(message);
    last_route_available_ = available;
    have_published_route_state_ = true;
  }

  rclcpp::Node::SharedPtr node_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr route_publisher_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr replan_event_publisher_;
  rclcpp::CallbackGroup::SharedPtr costmap_callback_group_;
  rclcpp::executors::SingleThreadedExecutor costmap_executor_;
  rclcpp::Subscription<nav2_msgs::msg::Costmap>::SharedPtr costmap_subscription_;
  std::chrono::steady_clock::time_point next_retry_{};
  std::chrono::steady_clock::time_point last_retry_{};
  geometry_msgs::msg::PoseStamped last_goal_;
  std::vector<uint8_t> latest_costmap_;
  openflex_nav_bt_plugins::StableCostmapChangeDetector costmap_change_detector_;
  uint32_t latest_costmap_width_{0U};
  uint32_t latest_costmap_height_{0U};
  float latest_costmap_resolution_{0.0F};
  double retry_period_{1.0};
  const std::chrono::steady_clock::duration min_retry_interval_{
    std::chrono::seconds(1)};
  bool holding_{false};
  bool costmap_changed_since_failure_{false};
  bool have_goal_{false};
  bool publish_route_available_{true};
  bool last_route_available_{true};
  bool have_published_route_state_{false};
};

// Halt FollowPath while global localization is unavailable, without failing
// NavigateToPose. A new RViz goal still preempts the running tree normally.
class PauseOnLocalizationLoss : public BT::DecoratorNode
{
public:
  PauseOnLocalizationLoss(const std::string & name, const BT::NodeConfiguration & config)
  : BT::DecoratorNode(name, config)
  {
    node_ = config.blackboard->get<rclcpp::Node::SharedPtr>("node");
    callback_group_ = node_->create_callback_group(
      rclcpp::CallbackGroupType::MutuallyExclusive, false);
    executor_.add_callback_group(callback_group_, node_->get_node_base_interface());
    rclcpp::SubscriptionOptions options;
    options.callback_group = callback_group_;
    subscription_ = node_->create_subscription<std_msgs::msg::String>(
      "/rtabmap/localization_state", rclcpp::QoS(10),
      [this](const std_msgs::msg::String::SharedPtr message) {state_ = message->data;},
      options);
  }

  static BT::PortsList providedPorts() {return {};}

  BT::NodeStatus tick() override
  {
    executor_.spin_some();
    if (state_ == "lost" || state_ == "searching" || state_ == "uninitialized") {
      if (child_node_->status() == BT::NodeStatus::RUNNING) {
        haltChild();
      }
      paused_ = true;
      return BT::NodeStatus::RUNNING;
    }
    if (paused_) {
      // A resumed tree starts at ComputePathToPose from the corrected pose.
      config().blackboard->set("path", nav_msgs::msg::Path{});
      paused_ = false;
    }
    const auto result = child_node_->executeTick();
    if (result != BT::NodeStatus::RUNNING) {
      resetChild();
    }
    return result;
  }

  void halt() override
  {
    paused_ = false;
    BT::DecoratorNode::halt();
  }

private:
  rclcpp::Node::SharedPtr node_;
  rclcpp::CallbackGroup::SharedPtr callback_group_;
  rclcpp::executors::SingleThreadedExecutor executor_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr subscription_;
  std::string state_;
  bool paused_{false};
};

// Keep the NavigateToPose action and target alive while an operator owns the
// chassis. After release, require fresh localization/costmaps and a settled
// odometry pose, then restart the child tree so it plans from the new pose.
class PauseOnManualOverride : public BT::DecoratorNode
{
public:
  PauseOnManualOverride(const std::string & name,
    const BT::NodeConfiguration & config)
  : BT::DecoratorNode(name, config)
  {
    node_ = config.blackboard->get<rclcpp::Node::SharedPtr>("node");
    route_publisher_ = node_->create_publisher<std_msgs::msg::Bool>(
      "/rtabmap/navigation_route_available", rclcpp::QoS(1).transient_local());
    callback_group_ = node_->create_callback_group(
      rclcpp::CallbackGroupType::MutuallyExclusive, false);
    executor_.add_callback_group(callback_group_, node_->get_node_base_interface());
    rclcpp::SubscriptionOptions options;
    options.callback_group = callback_group_;
    manual_subscription_ = node_->create_subscription<std_msgs::msg::Bool>(
      "/rtabmap/manual_override", rclcpp::QoS(10),
      [this](const std_msgs::msg::Bool::SharedPtr message) {
        const auto now = std::chrono::steady_clock::now();
        if (message->data) {
          manual_interrupted_ = true;
          manual_active_ = true;
        } else if (manual_active_) {
          manual_active_ = false;
          awaiting_resume_ = true;
          release_time_ = now;
          stable_since_ = {};
        }
      }, options);
    odometry_subscription_ = node_->create_subscription<nav_msgs::msg::Odometry>(
      "/odom_fused", rclcpp::SensorDataQoS(),
      [this](const nav_msgs::msg::Odometry::SharedPtr message) {
        const auto & pose = message->pose.pose;
        const auto & q = pose.orientation;
        latest_pose_ = {
          pose.position.x, pose.position.y,
          std::atan2(2.0 * (q.w * q.z + q.x * q.y),
            1.0 - 2.0 * (q.y * q.y + q.z * q.z))};
        last_odometry_at_ = std::chrono::steady_clock::now();
      }, options);
    global_costmap_subscription_ = node_->create_subscription<nav2_msgs::msg::Costmap>(
      "/global_costmap/costmap_raw", rclcpp::QoS(1),
      [this](const nav2_msgs::msg::Costmap::SharedPtr) {
        last_global_costmap_at_ = std::chrono::steady_clock::now();
      }, options);
    local_costmap_subscription_ = node_->create_subscription<nav2_msgs::msg::Costmap>(
      "/local_costmap/costmap_raw", rclcpp::QoS(1),
      [this](const nav2_msgs::msg::Costmap::SharedPtr) {
        last_local_costmap_at_ = std::chrono::steady_clock::now();
      }, options);
  }

  static BT::PortsList providedPorts()
  {
    return {
      BT::InputPort<double>("settle_duration", 0.5, "Required still time before replanning"),
      BT::InputPort<double>("pose_tolerance", 0.025, "Maximum pose drift during settling"),
      BT::InputPort<double>("heading_tolerance", 0.035, "Maximum yaw drift during settling"),
      BT::InputPort<double>("odometry_freshness", 0.5, "Maximum odometry age"),
      BT::InputPort<double>("costmap_freshness", 1.0, "Maximum costmap age")
    };
  }

  BT::NodeStatus tick() override
  {
    executor_.spin_some();
    if (manual_active_ || manual_interrupted_) {
      pauseChildForManualOverride();
      if (manual_active_) {
        return BT::NodeStatus::RUNNING;
      }
    }

    if (awaiting_resume_) {
      if (!resumeConditionsMet(std::chrono::steady_clock::now())) {
        return BT::NodeStatus::RUNNING;
      }
      config().blackboard->set("path", nav_msgs::msg::Path{});
      awaiting_resume_ = false;
      manual_interrupted_ = false;
      paused_ = false;
      stable_since_ = {};
      RCLCPP_INFO(node_->get_logger(),
        "Manual override released; replanning from the settled current pose");
    }

    const auto result = child_node_->executeTick();
    if (result != BT::NodeStatus::RUNNING) {
      resetChild();
    }
    return result;
  }

  void halt() override
  {
    if (!manual_active_) {
      manual_interrupted_ = false;
      awaiting_resume_ = false;
      paused_ = false;
      stable_since_ = {};
    }
    BT::DecoratorNode::halt();
    if (manual_active_) {
      publishRouteAvailable(false);
    }
  }

private:
  void pauseChildForManualOverride()
  {
    if (paused_) {
      return;
    }
    if (child_node_->status() == BT::NodeStatus::RUNNING) {
      haltChild();
    }
    config().blackboard->set("path", nav_msgs::msg::Path{});
    publishRouteAvailable(false);
    paused_ = true;
    awaiting_resume_ = true;
    stable_since_ = {};
    RCLCPP_INFO(node_->get_logger(),
      "Pausing navigation path tracking for manual chassis control");
  }

  bool resumeConditionsMet(std::chrono::steady_clock::time_point now)
  {
    const auto settle = getInput<double>("settle_duration").value();
    const auto odom_freshness = getInput<double>("odometry_freshness").value();
    const auto costmap_freshness = getInput<double>("costmap_freshness").value();
    const bool fresh_after_release = last_odometry_at_ > release_time_ &&
      last_global_costmap_at_ > release_time_ &&
      last_local_costmap_at_ > release_time_ &&
      now - last_odometry_at_ <= std::chrono::duration<double>(odom_freshness) &&
      now - last_global_costmap_at_ <= std::chrono::duration<double>(costmap_freshness) &&
      now - last_local_costmap_at_ <= std::chrono::duration<double>(costmap_freshness);
    if (!fresh_after_release) {
      stable_since_ = {};
      return false;
    }

    if (stable_since_ == std::chrono::steady_clock::time_point{}) {
      stable_since_ = now;
      stable_pose_ = latest_pose_;
      return false;
    }
    const auto pose_tolerance = getInput<double>("pose_tolerance").value();
    const auto heading_tolerance = getInput<double>("heading_tolerance").value();
    const double translation = std::hypot(
      latest_pose_[0] - stable_pose_[0], latest_pose_[1] - stable_pose_[1]);
    const double heading = std::abs(std::atan2(
      std::sin(latest_pose_[2] - stable_pose_[2]),
      std::cos(latest_pose_[2] - stable_pose_[2])));
    if (translation > pose_tolerance || heading > heading_tolerance) {
      stable_since_ = now;
      stable_pose_ = latest_pose_;
      return false;
    }
    return now - stable_since_ >= std::chrono::duration<double>(settle);
  }

  void publishRouteAvailable(bool available)
  {
    std_msgs::msg::Bool message;
    message.data = available;
    route_publisher_->publish(message);
  }

  rclcpp::Node::SharedPtr node_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr route_publisher_;
  rclcpp::CallbackGroup::SharedPtr callback_group_;
  rclcpp::executors::SingleThreadedExecutor executor_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr manual_subscription_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odometry_subscription_;
  rclcpp::Subscription<nav2_msgs::msg::Costmap>::SharedPtr global_costmap_subscription_;
  rclcpp::Subscription<nav2_msgs::msg::Costmap>::SharedPtr local_costmap_subscription_;
  std::chrono::steady_clock::time_point release_time_{};
  std::chrono::steady_clock::time_point last_odometry_at_{};
  std::chrono::steady_clock::time_point last_global_costmap_at_{};
  std::chrono::steady_clock::time_point last_local_costmap_at_{};
  std::chrono::steady_clock::time_point stable_since_{};
  std::array<double, 3> latest_pose_{};
  std::array<double, 3> stable_pose_{};
  bool manual_active_{false};
  bool manual_interrupted_{false};
  bool awaiting_resume_{false};
  bool paused_{false};
};

}  // namespace openflex_nav_bt_plugins

BT_REGISTER_NODES(factory)
{
  factory.registerNodeType<openflex_nav_bt_plugins::NavigationRecoveryEventPending>(
    "NavigationRecoveryEventPending");
  factory.registerNodeType<openflex_nav_bt_plugins::NavigationRecoveryEventAbsent>(
    "NavigationRecoveryEventAbsent");
  factory.registerNodeType<openflex_nav_bt_plugins::NavigationPathAvailable>(
    "NavigationPathAvailable");
  factory.registerNodeType<openflex_nav_bt_plugins::RunLocalEscape>("RunLocalEscape");
  factory.registerNodeType<openflex_nav_bt_plugins::SignalNavigationReplan>(
    "SignalNavigationReplan");
  factory.registerNodeType<openflex_nav_bt_plugins::FinishNavigationRecovery>(
    "FinishNavigationRecovery");
  factory.registerNodeType<openflex_nav_bt_plugins::ClearPath>("ClearPath");
  factory.registerNodeType<openflex_nav_bt_plugins::CommitPathCandidate>("CommitPathCandidate");
  factory.registerNodeType<openflex_nav_bt_plugins::DisplayFollowedPath>("DisplayFollowedPath");
  factory.registerNodeType<openflex_nav_bt_plugins::PathMuchBetter>("PathMuchBetter");
  factory.registerNodeType<openflex_nav_bt_plugins::AnnotatePathHeadings>("AnnotatePathHeadings");
  factory.registerNodeType<openflex_nav_bt_plugins::TrimPathForValidity>("TrimPathForValidity");
  factory.registerNodeType<openflex_nav_bt_plugins::DebouncePathInvalid>("DebouncePathInvalid");
  factory.registerNodeType<openflex_nav_bt_plugins::DeferPathValidationDuringCorrection>(
    "DeferPathValidationDuringCorrection");
  factory.registerNodeType<openflex_nav_bt_plugins::HoldAndReplan>("HoldAndReplan");
  factory.registerNodeType<openflex_nav_bt_plugins::PauseOnLocalizationLoss>("PauseOnLocalizationLoss");
  factory.registerNodeType<openflex_nav_bt_plugins::PauseOnManualOverride>("PauseOnManualOverride");
}
