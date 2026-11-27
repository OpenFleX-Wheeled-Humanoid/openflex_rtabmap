#pragma once

#include <chrono>
#include <cstdint>
#include <functional>
#include <memory>
#include <vector>

#include <QComboBox>
#include <QLabel>
#include <QPushButton>
#include <QTimer>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <nav2_msgs/action/follow_waypoints.hpp>
#include <nav2_msgs/action/navigate_through_poses.hpp>
#include <nav2_msgs/action/navigate_to_pose.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <rviz_common/panel.hpp>
#include <std_msgs/msg/string.hpp>

namespace openflex_navigation_rviz_panel
{

// Owns goals, not Nav2 lifecycle transitions. All ROS callbacks run on the Qt
// timer so a cancel/result and the next toolbar goal cannot race across threads.
class NavigationControlsPanel : public rviz_common::Panel
{
  Q_OBJECT

public:
  explicit NavigationControlsPanel(QWidget * parent = nullptr);
  void onInitialize() override;

private Q_SLOTS:
  void onNewGoal(double x, double y, double theta, QString frame);
  void onStart();
  void onPauseResume();
  void onCancel();
  void onReset();
  void onModeChanged(int index);

private:
  using Pose = geometry_msgs::msg::PoseStamped;
  using Navigate = nav2_msgs::action::NavigateToPose;
  using Waypoints = nav2_msgs::action::FollowWaypoints;
  using ThroughPoses = nav2_msgs::action::NavigateThroughPoses;
  enum class State {Idle, Sending, Running, Cancelling, Paused};
  enum class StopIntent {None, Cancel, Pause, Reset, Replace};

  void dispatch();
  void requestStop(StopIntent intent);
  void finish(rclcpp_action::ResultCode code);
  void updateButtons();
  void tick();
  bool serverReady() const;

  template<typename Action>
  void send(
    const typename rclcpp_action::Client<Action>::SharedPtr & client,
    const typename Action::Goal & goal);

  rclcpp::Node::SharedPtr node_;
  std::unique_ptr<rclcpp::executors::SingleThreadedExecutor> executor_;
  rclcpp_action::Client<Navigate>::SharedPtr navigate_client_;
  rclcpp_action::Client<Waypoints>::SharedPtr waypoint_client_;
  rclcpp_action::Client<ThroughPoses>::SharedPtr through_client_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr localization_subscription_;
  std::function<void()> cancel_active_;
  QTimer * timer_{nullptr};
  QComboBox * mode_{nullptr};
  QLabel * availability_{nullptr};
  QLabel * localization_{nullptr};
  QLabel * status_{nullptr};
  QPushButton * start_{nullptr};
  QPushButton * pause_{nullptr};
  QPushButton * cancel_{nullptr};
  QPushButton * reset_{nullptr};
  State state_{State::Idle};
  StopIntent stop_intent_{StopIntent::None};
  std::vector<Pose> targets_;
  std::vector<Pose> active_targets_;
  size_t resume_index_{0};
  uint64_t generation_{0};
  bool cancel_inflight_{false};
  std::chrono::steady_clock::time_point cancel_sent_at_;
};

}  // namespace openflex_navigation_rviz_panel
