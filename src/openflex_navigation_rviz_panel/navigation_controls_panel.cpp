#include "openflex_navigation_rviz_panel/navigation_controls_panel.hpp"

#include <algorithm>
#include <cmath>
#include <type_traits>

#include <QHBoxLayout>
#include <QVBoxLayout>
#include <nav2_rviz_plugins/goal_common.hpp>
#include <pluginlib/class_list_macros.hpp>

namespace openflex_navigation_rviz_panel
{

NavigationControlsPanel::NavigationControlsPanel(QWidget * parent)
: rviz_common::Panel(parent)
{
  auto * layout = new QVBoxLayout(this);
  availability_ = new QLabel("Navigation: waiting for server");
  availability_->setObjectName("navigation_availability");
  localization_ = new QLabel("Localization: waiting for status");
  status_ = new QLabel("Select a target with the Nav2 Goal tool.");
  status_->setObjectName("navigation_status");
  status_->setWordWrap(true);
  mode_ = new QComboBox;
  mode_->setObjectName("navigation_mode");
  mode_->addItems({"Single Goal", "Waypoints", "Through Poses"});
  auto * help = new QLabel(
    "Single Goal starts on click. For a route, collect Nav2 Goal targets and click Start Route.");
  help->setWordWrap(true);
  layout->addWidget(availability_);
  layout->addWidget(localization_);
  layout->addWidget(mode_);
  layout->addWidget(help);
  layout->addWidget(status_);
  auto * row = new QHBoxLayout;
  start_ = new QPushButton("Retry Goal");
  pause_ = new QPushButton("Pause");
  cancel_ = new QPushButton("Cancel");
  reset_ = new QPushButton("Reset");
  start_->setObjectName("navigation_start");
  pause_->setObjectName("navigation_pause");
  cancel_->setObjectName("navigation_cancel");
  reset_->setObjectName("navigation_reset");
  start_->setToolTip("Send the retained target again, or start the collected route.");
  pause_->setToolTip("Stop the current task; Resume continues toward its remaining targets.");
  cancel_->setToolTip("Cancel the task. The target is kept for Retry Goal.");
  reset_->setToolTip("Cancel and clear targets. Keep localization and Nav2 running.");
  for (auto * button : {start_, pause_, cancel_, reset_}) {
    row->addWidget(button);
  }
  layout->addLayout(row);
  connect(start_, &QPushButton::clicked, this, &NavigationControlsPanel::onStart);
  connect(pause_, &QPushButton::clicked, this, &NavigationControlsPanel::onPauseResume);
  connect(cancel_, &QPushButton::clicked, this, &NavigationControlsPanel::onCancel);
  connect(reset_, &QPushButton::clicked, this, &NavigationControlsPanel::onReset);
  connect(mode_, QOverload<int>::of(&QComboBox::currentIndexChanged),
    this, &NavigationControlsPanel::onModeChanged);
  updateButtons();
}

void NavigationControlsPanel::onInitialize()
{
  if (!rclcpp::ok()) {
    rclcpp::init(0, nullptr);
  }
  node_ = std::make_shared<rclcpp::Node>(
    "openflex_navigation_controls", rclcpp::NodeOptions().use_global_arguments(false));
  navigate_client_ = rclcpp_action::create_client<Navigate>(node_, "navigate_to_pose");
  waypoint_client_ = rclcpp_action::create_client<Waypoints>(node_, "follow_waypoints");
  through_client_ = rclcpp_action::create_client<ThroughPoses>(node_, "navigate_through_poses");
  localization_subscription_ = node_->create_subscription<std_msgs::msg::String>(
    "/rtabmap/localization_state", 2,
    [this](std_msgs::msg::String::ConstSharedPtr message) {
      localization_->setText("Localization: " + QString::fromStdString(message->data));
    });
  executor_ = std::make_unique<rclcpp::executors::SingleThreadedExecutor>();
  executor_->add_node(node_);
  connect(&nav2_rviz_plugins::GoalUpdater, &nav2_rviz_plugins::GoalPoseUpdater::updateGoal,
    this, &NavigationControlsPanel::onNewGoal);
  timer_ = new QTimer(this);
  connect(timer_, &QTimer::timeout, this, &NavigationControlsPanel::tick);
  timer_->start(50);
}

bool NavigationControlsPanel::serverReady() const
{
  if (!node_) {
    return false;
  }
  switch (mode_->currentIndex()) {
    case 1: return waypoint_client_->action_server_is_ready();
    case 2: return through_client_->action_server_is_ready();
    default: return navigate_client_->action_server_is_ready();
  }
}

void NavigationControlsPanel::tick()
{
  if (!rclcpp::ok()) {
    return;
  }
  // One spin_some round can keep taking feedback from an action waitable and
  // starve its goal/cancel response. Drain ready work with a bounded UI budget.
  executor_->spin_all(std::chrono::milliseconds(5));
  if (cancel_inflight_ &&
    std::chrono::steady_clock::now() - cancel_sent_at_ > std::chrono::seconds(5))
  {
    cancel_inflight_ = false;
    status_->setText("Cancel response timed out. Retry Cancel; waiting for the task to stop.");
  }
  availability_->setText(serverReady() ? "Navigation: server available" :
    "Navigation: waiting for server");
  updateButtons();
}

void NavigationControlsPanel::onNewGoal(double x, double y, double theta, QString frame)
{
  if (!node_ || frame.isEmpty() || !std::isfinite(x) || !std::isfinite(y) ||
    !std::isfinite(theta))
  {
    status_->setText("Invalid goal: select a finite pose in a valid frame.");
    return;
  }
  Pose pose;
  pose.header.frame_id = frame.toStdString();
  pose.header.stamp = node_->now();
  pose.pose.position.x = x;
  pose.pose.position.y = y;
  pose.pose.orientation.z = std::sin(theta * 0.5);
  pose.pose.orientation.w = std::cos(theta * 0.5);
  if (mode_->currentIndex() != 0) {
    if (state_ != State::Idle) {
      status_->setText("Cancel or finish the current route before collecting more targets.");
      return;
    }
    targets_.push_back(pose);
    status_->setText(QString("Collected %1 targets. Click Start Route.").arg(targets_.size()));
  } else {
    targets_ = {pose};
    if (state_ == State::Idle || state_ == State::Paused) {
      dispatch();
    } else {
      requestStop(StopIntent::Replace);
    }
  }
  updateButtons();
}

void NavigationControlsPanel::onStart()
{
  if (state_ == State::Idle) {
    dispatch();
  }
}

void NavigationControlsPanel::dispatch()
{
  if (targets_.empty()) {
    status_->setText("Select a target with the Nav2 Goal tool first.");
    return;
  }
  if (!serverReady()) {
    state_ = State::Idle;
    status_->setText("Navigation server unavailable. Wait for bringup, then retry.");
    updateButtons();
    return;
  }
  active_targets_ = targets_;
  for (auto & pose : active_targets_) {
    pose.header.stamp = node_->now();
  }
  resume_index_ = 0;
  stop_intent_ = StopIntent::None;
  cancel_active_ = {};
  cancel_inflight_ = false;
  state_ = State::Sending;
  ++generation_;
  status_->setText("Sending navigation request...");
  try {
    switch (mode_->currentIndex()) {
      case 1: {
        Waypoints::Goal goal;
        goal.poses = active_targets_;
        send<Waypoints>(waypoint_client_, goal);
        break;
      }
      case 2: {
        ThroughPoses::Goal goal;
        goal.poses = active_targets_;
        send<ThroughPoses>(through_client_, goal);
        break;
      }
      default: {
        Navigate::Goal goal;
        goal.pose = active_targets_.front();
        send<Navigate>(navigate_client_, goal);
        break;
      }
    }
  } catch (const std::exception & error) {
    state_ = State::Idle;
    status_->setText("Unable to send goal: " + QString::fromUtf8(error.what()));
  }
  updateButtons();
}

template<typename Action>
void NavigationControlsPanel::send(
  const typename rclcpp_action::Client<Action>::SharedPtr & client,
  const typename Action::Goal & goal)
{
  using Handle = rclcpp_action::ClientGoalHandle<Action>;
  const auto generation = generation_;
  std::weak_ptr<rclcpp_action::Client<Action>> weak_client = client;
  typename rclcpp_action::Client<Action>::SendGoalOptions options;
  options.goal_response_callback =
    [this, weak_client, generation](typename Handle::SharedPtr handle) {
      if (generation != generation_) {
        return;
      }
      if (!handle) {
        if (stop_intent_ == StopIntent::Replace) {
          state_ = State::Idle;
          dispatch();
        } else {
          state_ = State::Idle;
          stop_intent_ = StopIntent::None;
          status_->setText("Goal rejected. Check navigation readiness and retry.");
          updateButtons();
        }
        return;
      }
      const auto client = weak_client.lock();
      if (!client) {
        return;
      }
      cancel_active_ = [this, client, handle, generation]() {
          cancel_inflight_ = true;
          cancel_sent_at_ = std::chrono::steady_clock::now();
          client->async_cancel_goal(handle, [this, generation](auto response) {
              if (generation != generation_) {
                return;
              }
              cancel_inflight_ = false;
              if (state_ != State::Cancelling) {
                return;
              }
              if (response->goals_canceling.empty()) {
                status_->setText("Cancel not confirmed; waiting for task result. Retry Cancel if needed.");
              } else {
                status_->setText("Cancel accepted; waiting for the task to finish stopping.");
              }
              updateButtons();
            });
        };
      state_ = State::Running;
      if (stop_intent_ != StopIntent::None) {
        requestStop(stop_intent_);
      } else {
        status_->setText("Navigating...");
        updateButtons();
      }
    };
  options.feedback_callback =
    [this, generation](typename Handle::SharedPtr,
      const std::shared_ptr<const typename Action::Feedback> feedback) {
      if (generation != generation_) {
        return;
      }
      if constexpr (std::is_same_v<Action, Waypoints>) {
        resume_index_ = std::min<size_t>(feedback->current_waypoint, active_targets_.size() - 1);
        if (state_ == State::Running) {
          status_->setText(QString("Route progress: waypoint %1 of %2.").arg(
              resume_index_ + 1).arg(active_targets_.size()));
        }
      } else if constexpr (std::is_same_v<Action, ThroughPoses>) {
        if (feedback->number_of_poses_remaining > 0 &&
          static_cast<size_t>(feedback->number_of_poses_remaining) <= active_targets_.size())
        {
          resume_index_ = active_targets_.size() - feedback->number_of_poses_remaining;
          if (state_ == State::Running) {
            status_->setText(QString("Route progress: %1 of %2 poses remain.").arg(
                feedback->number_of_poses_remaining).arg(active_targets_.size()));
          }
        }
      }
    };
  options.result_callback = [this, generation](const typename Handle::WrappedResult & result) {
      if (generation == generation_) {
        finish(result.code);
        if constexpr (std::is_same_v<Action, Waypoints>) {
          if (state_ == State::Idle && result.code == rclcpp_action::ResultCode::SUCCEEDED &&
            result.result && !result.result->missed_waypoints.empty())
          {
            status_->setText(QString("Route finished with %1 missed waypoints.").arg(
                result.result->missed_waypoints.size()));
          }
        }
      }
    };
  client->async_send_goal(goal, options);
}

void NavigationControlsPanel::requestStop(StopIntent intent)
{
  stop_intent_ = intent;
  state_ = State::Cancelling;
  status_->setText(intent == StopIntent::Replace ?
    "Stopping the previous task before sending the new goal..." : "Cancelling current task...");
  if (cancel_active_ && !cancel_inflight_) {
    try {
      cancel_active_();
    } catch (const std::exception & error) {
      cancel_inflight_ = false;
      status_->setText("Cancel failed; retry Cancel: " + QString::fromUtf8(error.what()));
    }
  }
  updateButtons();
}

void NavigationControlsPanel::finish(rclcpp_action::ResultCode code)
{
  const auto intent = stop_intent_;
  cancel_active_ = {};
  cancel_inflight_ = false;
  stop_intent_ = StopIntent::None;
  state_ = State::Idle;
  if (intent == StopIntent::Replace) {
    dispatch();
    return;
  }
  if (intent == StopIntent::Reset) {
    targets_.clear();
    status_->setText("Targets cleared. Select a new Nav2 Goal.");
  } else if (code == rclcpp_action::ResultCode::SUCCEEDED) {
    status_->setText("Navigation completed.");
  } else if (intent == StopIntent::Pause && code == rclcpp_action::ResultCode::CANCELED) {
    targets_.assign(active_targets_.begin() + resume_index_, active_targets_.end());
    state_ = State::Paused;
    status_->setText("Paused. Click Resume to continue toward the remaining targets.");
  } else if (code == rclcpp_action::ResultCode::CANCELED) {
    status_->setText("Cancelled. Select a new goal or click Retry Goal.");
  } else {
    status_->setText("Navigation failed. Check the route/localization, then retry.");
  }
  updateButtons();
}

void NavigationControlsPanel::onPauseResume()
{
  if (state_ == State::Paused) {
    dispatch();
  } else if (state_ == State::Sending || state_ == State::Running) {
    requestStop(StopIntent::Pause);
  }
}

void NavigationControlsPanel::onCancel()
{
  if (state_ == State::Paused) {
    state_ = State::Idle;
    status_->setText("Cancelled. Select a new goal or click Retry Goal.");
    updateButtons();
  } else if (state_ != State::Idle) {
    requestStop(StopIntent::Cancel);
  }
}

void NavigationControlsPanel::onReset()
{
  targets_.clear();
  if (state_ == State::Idle || state_ == State::Paused) {
    state_ = State::Idle;
    status_->setText("Targets cleared. Select a new Nav2 Goal.");
    updateButtons();
  } else {
    requestStop(StopIntent::Reset);
  }
}

void NavigationControlsPanel::onModeChanged(int)
{
  targets_.clear();
  status_->setText("Mode changed. Select targets with the Nav2 Goal tool.");
  updateButtons();
}

void NavigationControlsPanel::updateButtons()
{
  const bool idle = state_ == State::Idle;
  const bool paused = state_ == State::Paused;
  mode_->setEnabled(idle);
  start_->setText(mode_->currentIndex() == 0 ? "Retry Goal" : "Start Route");
  start_->setEnabled(idle && !targets_.empty() && serverReady());
  pause_->setText(paused ? "Resume" : "Pause");
  pause_->setEnabled(state_ == State::Sending || state_ == State::Running ||
    (paused && serverReady()));
  cancel_->setEnabled(!idle && !cancel_inflight_);
  reset_->setEnabled(!targets_.empty() || !idle);
}

}  // namespace openflex_navigation_rviz_panel

PLUGINLIB_EXPORT_CLASS(
  openflex_navigation_rviz_panel::NavigationControlsPanel, rviz_common::Panel)
