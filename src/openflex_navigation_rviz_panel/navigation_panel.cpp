#include "openflex_navigation_rviz_panel/navigation_panel.hpp"

#include <QGroupBox>
#include <QHBoxLayout>
#include <QTimer>
#include <QVBoxLayout>
#include <pluginlib/class_list_macros.hpp>

namespace openflex_navigation_rviz_panel
{

SpeedLimitsPanel::SpeedLimitsPanel(QWidget * parent)
: rviz_common::Panel(parent)
{
  setupUi();
}

void SpeedLimitsPanel::onInitialize()
{
  setupRos();
  ros_spin_timer_ = new QTimer(this);
  connect(ros_spin_timer_, &QTimer::timeout, this, [this]() {
    if (node_) {
      rclcpp::spin_some(node_);
    }
  });
  ros_spin_timer_->start(50);
  onLinearSpeedChanged(linear_speed_slider_->value());
  onYawSpeedChanged(yaw_speed_slider_->value());
}

void SpeedLimitsPanel::setupUi()
{
  auto * root = new QVBoxLayout();
  root->setContentsMargins(8, 6, 8, 6);
  root->setSpacing(6);

  auto * speed_group = new QGroupBox(QStringLiteral("Navigation Speed Limits"));
  auto * speed_layout = new QVBoxLayout(speed_group);
  linear_speed_slider_ = new QSlider(Qt::Horizontal);
  linear_speed_slider_->setRange(10, 100);
  linear_speed_slider_->setValue(15);
  linear_speed_label_ = new QLabel();
  yaw_speed_slider_ = new QSlider(Qt::Horizontal);
  yaw_speed_slider_->setRange(20, 100);
  yaw_speed_slider_->setValue(50);
  yaw_speed_label_ = new QLabel();
  speed_layout->addWidget(new QLabel(QStringLiteral("Linear Speed Limit")));
  speed_layout->addWidget(linear_speed_slider_);
  speed_layout->addWidget(linear_speed_label_);
  speed_layout->addWidget(new QLabel(QStringLiteral("Yaw Speed Limit")));
  speed_layout->addWidget(yaw_speed_slider_);
  speed_layout->addWidget(yaw_speed_label_);
  root->addWidget(speed_group);

  // WS5's simulator-only controls (sim object placement) are not part of this
  // package because the simulator is not included.
  root->addStretch();
  setLayout(root);

  connect(linear_speed_slider_, &QSlider::valueChanged, this, &SpeedLimitsPanel::onLinearSpeedChanged);
  connect(yaw_speed_slider_, &QSlider::valueChanged, this, &SpeedLimitsPanel::onYawSpeedChanged);
}

void SpeedLimitsPanel::setupRos()
{
  if (!rclcpp::ok()) {
    int argc = 0;
    char ** argv = nullptr;
    rclcpp::init(argc, argv);
  }
  node_ = std::make_shared<rclcpp::Node>("openflex_navigation_rviz_panel");
  linear_speed_publisher_ = node_->create_publisher<std_msgs::msg::Float64>(
    "/rtabmap/navigation_speed_limit", 10);
  yaw_speed_publisher_ = node_->create_publisher<std_msgs::msg::Float64>(
    "/rtabmap/navigation_yaw_speed_limit", 10);
  active_linear_speed_subscription_ = node_->create_subscription<std_msgs::msg::Float64>(
    "/rtabmap/navigation_speed_limit_active", 10,
    [this](std_msgs::msg::Float64::SharedPtr speed) {
      active_linear_speed_ = speed->data;
      updateSpeedLabels();
    });
  active_yaw_speed_subscription_ = node_->create_subscription<std_msgs::msg::Float64>(
    "/rtabmap/navigation_yaw_speed_limit_active", 10,
    [this](std_msgs::msg::Float64::SharedPtr speed) {
      active_yaw_speed_ = speed->data;
      updateSpeedLabels();
    });
}

void SpeedLimitsPanel::onLinearSpeedChanged(int value)
{
  linear_speed_ = static_cast<double>(value) / 100.0;
  updateSpeedLabels();
  if (linear_speed_publisher_) {
    linear_speed_publisher_->publish(std_msgs::msg::Float64().set__data(linear_speed_));
  }
}

void SpeedLimitsPanel::onYawSpeedChanged(int value)
{
  yaw_speed_ = static_cast<double>(value) / 100.0;
  updateSpeedLabels();
  if (yaw_speed_publisher_) {
    yaw_speed_publisher_->publish(std_msgs::msg::Float64().set__data(yaw_speed_));
  }
}

void SpeedLimitsPanel::updateSpeedLabels()
{
  const QString active_linear = active_linear_speed_ > 0.0 ?
    QString("%1 m/s").arg(active_linear_speed_, 0, 'f', 2) : QStringLiteral("Waiting for controller");
  const QString active_yaw = active_yaw_speed_ > 0.0 ?
    QString("%1 rad/s").arg(active_yaw_speed_, 0, 'f', 2) : QStringLiteral("Waiting for controller");
  linear_speed_label_->setText(
    QString("Requested %1 | Active %2").arg(linear_speed_, 0, 'f', 2).arg(active_linear));
  yaw_speed_label_->setText(
    QString("Requested %1 | Active %2").arg(yaw_speed_, 0, 'f', 2).arg(active_yaw));
}

void SpeedLimitsPanel::save(rviz_common::Config config) const
{
  rviz_common::Panel::save(config);
}

void SpeedLimitsPanel::load(const rviz_common::Config & config)
{
  rviz_common::Panel::load(config);
}

}  // namespace openflex_navigation_rviz_panel

PLUGINLIB_EXPORT_CLASS(
  openflex_navigation_rviz_panel::SpeedLimitsPanel, rviz_common::Panel)
