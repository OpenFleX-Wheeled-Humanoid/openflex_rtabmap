#pragma once

#include <memory>
#include <string>

#include <QLabel>
#include <QSlider>
#include <QTimer>

#include <rclcpp/rclcpp.hpp>
#include <rviz_common/panel.hpp>
#include <std_msgs/msg/float64.hpp>

namespace openflex_navigation_rviz_panel
{

class SpeedLimitsPanel : public rviz_common::Panel
{
  Q_OBJECT

public:
  explicit SpeedLimitsPanel(QWidget * parent = nullptr);
  ~SpeedLimitsPanel() override = default;
  void onInitialize() override;
  void save(rviz_common::Config config) const override;
  void load(const rviz_common::Config & config) override;

private Q_SLOTS:
  void onLinearSpeedChanged(int value);
  void onYawSpeedChanged(int value);

private:
  void setupUi();
  void setupRos();
  void updateSpeedLabels();

  rclcpp::Node::SharedPtr node_;
  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr linear_speed_publisher_;
  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr yaw_speed_publisher_;
  rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr active_linear_speed_subscription_;
  rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr active_yaw_speed_subscription_;

  QSlider * linear_speed_slider_{nullptr};
  QSlider * yaw_speed_slider_{nullptr};
  QLabel * linear_speed_label_{nullptr};
  QLabel * yaw_speed_label_{nullptr};
  QTimer * ros_spin_timer_{nullptr};

  double linear_speed_{0.15};
  double yaw_speed_{0.50};
  double active_linear_speed_{-1.0};
  double active_yaw_speed_{-1.0};
};

}  // namespace openflex_navigation_rviz_panel
