#include "transient_obstacle_layer/transient_obstacle_layer.hpp"

#include <algorithm>
#include <cmath>
#include <functional>
#include <limits>
#include <utility>

#include "nav2_costmap_2d/cost_values.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "sensor_msgs/point_cloud2_iterator.hpp"
#include "tf2_sensor_msgs/tf2_sensor_msgs.hpp"

namespace transient_obstacle_layer
{

namespace
{
// The no-return and full clouds leave the preprocessor with the scan stamp, often a
// few ms before odom->base_link for that stamp: both costmaps rejected these clouds
// with "extrapolation into the future" about every 2 s in
// navigation_session_20261111_181714. Wait briefly instead of dropping the scan.
const tf2::Duration kTransformWait = tf2::durationFromSec(0.10);
}  // namespace

TransientObstacleLayer::~TransientObstacleLayer()
{
  // Stop delivery before the costmap base class tears down TF and node state.
  cloud_subscription_.reset();
  clearing_subscription_.reset();
  no_return_subscription_.reset();
  correction_request_subscription_.reset();
  localization_subscription_.reset();
  std::lock_guard<std::mutex> lock(mutex_);
  callback_group_.reset();
}

void TransientObstacleLayer::createSubscription()
{
  auto node = node_.lock();
  if (!node) {
    return;
  }
  if (!callback_group_) {
    callback_group_ = node->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
  }
  rclcpp::SubscriptionOptions options;
  options.callback_group = callback_group_;
  if (!cloud_subscription_) {
    cloud_subscription_ = node->create_subscription<sensor_msgs::msg::PointCloud2>(
      topic_, rclcpp::SensorDataQoS().keep_last(2),
      std::bind(&TransientObstacleLayer::cloudCallback, this, std::placeholders::_1), options);
  }
  if (!memory_clearing_topic_.empty() && !clearing_subscription_) {
    clearing_subscription_ = node->create_subscription<sensor_msgs::msg::PointCloud2>(
      memory_clearing_topic_, rclcpp::SensorDataQoS().keep_last(1),
      std::bind(&TransientObstacleLayer::clearingCallback, this, std::placeholders::_1), options);
  }
  if (!memory_no_return_clearing_topic_.empty() && !no_return_subscription_) {
    no_return_subscription_ = node->create_subscription<sensor_msgs::msg::PointCloud2>(
      memory_no_return_clearing_topic_, rclcpp::SensorDataQoS().keep_last(1),
      std::bind(&TransientObstacleLayer::noReturnClearingCallback, this, std::placeholders::_1), options);
  }
  if (!localization_subscription_) {
    localization_subscription_ = node->create_subscription<std_msgs::msg::String>(
      localization_state_topic_, rclcpp::QoS(2),
      std::bind(
        &TransientObstacleLayer::localizationStateCallback, this, std::placeholders::_1), options);
  }
  if (pause_on_localization_correction_ && !correction_request_subscription_) {
    correction_request_subscription_ = node->create_subscription<std_msgs::msg::String>(
      correction_request_topic_, rclcpp::QoS(2),
      std::bind(
        &TransientObstacleLayer::correctionRequestCallback, this, std::placeholders::_1), options);
  }
  if (pause_on_localization_correction_ && !correction_status_publisher_) {
    correction_status_publisher_ = node->create_publisher<std_msgs::msg::String>(
      correction_status_topic_, rclcpp::QoS(2));
  }
}

void TransientObstacleLayer::onInitialize()
{
  auto node = node_.lock();
  if (!node) {
    throw std::runtime_error("TransientObstacleLayer parent node expired");
  }

  declareParameter("enabled", rclcpp::ParameterValue(true));
  declareParameter("topic", rclcpp::ParameterValue(std::string("/rtabmap/livox_local_confirmed")));
  declareParameter("input_height_filtered", rclcpp::ParameterValue(false));
  declareParameter("min_obstacle_height", rclcpp::ParameterValue(-0.10));
  declareParameter("max_obstacle_height", rclcpp::ParameterValue(2.5));
  declareParameter("cloud_timeout", rclcpp::ParameterValue(0.50));
  declareParameter("max_cloud_age", rclcpp::ParameterValue(0.45));
  declareParameter("obstacle_cost", rclcpp::ParameterValue(static_cast<int>(nav2_costmap_2d::LETHAL_OBSTACLE)));

  declareParameter("robot_frame", rclcpp::ParameterValue(robot_frame_));
  declareParameter("memory_frame", rclcpp::ParameterValue(memory_frame_));
  declareParameter(
    "localization_state_topic", rclcpp::ParameterValue(localization_state_topic_));
  declareParameter(
    "correction_request_topic", rclcpp::ParameterValue(correction_request_topic_));
  declareParameter(
    "correction_status_topic", rclcpp::ParameterValue(correction_status_topic_));
  declareParameter(
    "pause_on_localization_correction", rclcpp::ParameterValue(false));
  declareParameter("hold_duration", rclcpp::ParameterValue(hold_duration_));
  declareParameter("memory_duration", rclcpp::ParameterValue(memory_params_.duration));
  declareParameter("memory_max_range", rclcpp::ParameterValue(memory_params_.max_range));
  declareParameter("memory_sensor_offset", rclcpp::ParameterValue(memory_params_.sensor_offset));
  declareParameter("memory_sensor_height", rclcpp::ParameterValue(memory_params_.sensor_height));
  declareParameter("memory_clear_margin", rclcpp::ParameterValue(memory_params_.clear_margin));
  declareParameter(
    "memory_clear_height_tolerance", rclcpp::ParameterValue(memory_params_.height_tolerance));
  declareParameter(
    "memory_clear_height_tolerance_above",
    rclcpp::ParameterValue(memory_params_.height_tolerance_above));
  declareParameter(
    "memory_clear_min_height", rclcpp::ParameterValue(memory_params_.clear_min_height));
  declareParameter("memory_clearing_topic", rclcpp::ParameterValue(memory_clearing_topic_));

  declareParameter("memory_no_return_clearing_topic", rclcpp::ParameterValue(memory_no_return_clearing_topic_));
  node->get_parameter(getFullName("memory_no_return_clearing_topic"), memory_no_return_clearing_topic_);
  node->get_parameter(getFullName("enabled"), enabled_);
  node->get_parameter(getFullName("topic"), topic_);
  node->get_parameter(getFullName("input_height_filtered"), input_height_filtered_);
  node->get_parameter(getFullName("min_obstacle_height"), min_obstacle_height_);
  node->get_parameter(getFullName("max_obstacle_height"), max_obstacle_height_);
  node->get_parameter(getFullName("cloud_timeout"), cloud_timeout_);
  node->get_parameter(getFullName("max_cloud_age"), max_cloud_age_);
  int obstacle_cost = static_cast<int>(obstacle_cost_);
  node->get_parameter(getFullName("obstacle_cost"), obstacle_cost);
  obstacle_cost_ = static_cast<unsigned char>(std::clamp(obstacle_cost, 1, 254));

  node->get_parameter(getFullName("robot_frame"), robot_frame_);
  node->get_parameter(getFullName("memory_frame"), memory_frame_);
  node->get_parameter(getFullName("localization_state_topic"), localization_state_topic_);
  node->get_parameter(getFullName("correction_request_topic"), correction_request_topic_);
  node->get_parameter(getFullName("correction_status_topic"), correction_status_topic_);
  node->get_parameter(
    getFullName("pause_on_localization_correction"), pause_on_localization_correction_);
  node->get_parameter(getFullName("hold_duration"), hold_duration_);
  node->get_parameter(getFullName("memory_duration"), memory_params_.duration);
  node->get_parameter(getFullName("memory_max_range"), memory_params_.max_range);
  node->get_parameter(getFullName("memory_sensor_offset"), memory_params_.sensor_offset);
  node->get_parameter(getFullName("memory_sensor_height"), memory_params_.sensor_height);
  node->get_parameter(getFullName("memory_clear_margin"), memory_params_.clear_margin);
  node->get_parameter(
    getFullName("memory_clear_height_tolerance"), memory_params_.height_tolerance);
  node->get_parameter(
    getFullName("memory_clear_height_tolerance_above"), memory_params_.height_tolerance_above);
  node->get_parameter(getFullName("memory_clear_min_height"), memory_params_.clear_min_height);
  node->get_parameter(getFullName("memory_clearing_topic"), memory_clearing_topic_);
  memory_params_.resolution = layered_costmap_->getCostmap()->getResolution();
  memory_.configure(memory_params_);
  hold_.configure(hold_duration_, memory_params_.resolution);

  createSubscription();
  matchSize();
  reset();
  current_ = false;
  RCLCPP_INFO(logger_, "Transient dynamic layer listening on %s", topic_.c_str());
  RCLCPP_INFO(
    logger_, "Obstacle memory waits for verified localization on %s; cleared by rays of %s",
    localization_state_topic_.c_str(),
    memory_clearing_topic_.empty() ? topic_.c_str() : memory_clearing_topic_.c_str());
}

void TransientObstacleLayer::activate()
{
  enabled_ = true;
  createSubscription();
}

void TransientObstacleLayer::deactivate()
{
  enabled_ = false;
  no_return_subscription_.reset();
  cloud_subscription_.reset();
  clearing_subscription_.reset();
}

void TransientObstacleLayer::reset()
{
  std::lock_guard<std::mutex> lock(mutex_);
  current_cells_.clear();
  previous_cells_.clear();
  memory_.clear();
  hold_.clear();
  held_cells_.clear();
  have_current_cloud_ = false;
  fresh_cloud_update_pending_ = false;
  last_cloud_stamp_ = rclcpp::Time(0, 0, RCL_ROS_TIME);
  current_ = false;
  if (getSizeInCellsX() > 0 && getSizeInCellsY() > 0) {resetMaps();}
}

void TransientObstacleLayer::matchSize()
{
  if (layered_costmap_ == nullptr) {
    return;
  }
  nav2_costmap_2d::Costmap2D * master = layered_costmap_->getCostmap();
  if (master != nullptr) {
    nav2_costmap_2d::CostmapLayer::matchSize();
    setDefaultValue(nav2_costmap_2d::NO_INFORMATION);
    resetMaps();
  }
}

bool TransientObstacleLayer::pointIsValid(double x, double y, double z) const
{
  if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z) ||
    (!input_height_filtered_ && (z < min_obstacle_height_ || z > max_obstacle_height_)))
  {
    return false;
  }
  return true;
}

void TransientObstacleLayer::cloudCallback(
  const sensor_msgs::msg::PointCloud2::SharedPtr message)
{
  try {
    auto node = node_.lock();
    if (!node) {
      return;
    }
    const auto now = node->now();
    const rclcpp::Time stamp(message->header.stamp, now.get_clock_type());
    const double age = (now - stamp).seconds();
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (pause_on_localization_correction_ && correction_active_) {
        return;
      }
      if (waiting_for_cloud_ && stamp <= correction_resume_stamp_) {
        return;
      }
      if (stamp.nanoseconds() <= 0 || age < -0.10 || age > max_cloud_age_ ||
        (last_cloud_stamp_.nanoseconds() > 0 && stamp <= last_cloud_stamp_))
      {
        RCLCPP_WARN_THROTTLE(logger_, *clock_, 5000,
          "Transient obstacle cloud rejected on %s: age=%.3f s, stamp=%ld, last=%ld",
          topic_.c_str(), age, stamp.nanoseconds(), last_cloud_stamp_.nanoseconds());
        return;
      }
    }
    geometry_msgs::msg::TransformStamped transform = tf_->lookupTransform(
      layered_costmap_->getGlobalFrameID(), message->header.frame_id,
      tf2_ros::fromMsg(message->header.stamp));
    sensor_msgs::msg::PointCloud2 transformed;
    tf2::doTransform(*message, transformed, transform);

    sensor_msgs::PointCloud2ConstIterator<float> x_it(transformed, "x");
    sensor_msgs::PointCloud2ConstIterator<float> y_it(transformed, "y");
    sensor_msgs::PointCloud2ConstIterator<float> z_it(transformed, "z");
    std::vector<WorldCell> cells;
    for (; x_it != x_it.end();
         ++x_it, ++y_it, ++z_it) {
      const double x = static_cast<double>(*x_it);
      const double y = static_cast<double>(*y_it);
      const double z = static_cast<double>(*z_it);
      if (pointIsValid(x, y, z)) {
        cells.push_back({x, y});
      }
    }

    bool memory_frame_available = false;
    std::vector<MemoryPoint> memory_points;
    RobotPose memory_robot_pose{};
    bool memory_enabled = false;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      memory_enabled = localization_memory_gate_.enabled();
    }
    if (memory_enabled) {
      memory_frame_available = toMemoryFrame(*message, memory_points, memory_robot_pose);
      memory_points.erase(
        std::remove_if(memory_points.begin(), memory_points.end(),
        [this](const MemoryPoint & p) {return !pointIsValid(p.x, p.y, p.z);}),
        memory_points.end());
    }

    std::lock_guard<std::mutex> lock(mutex_);
    if ((pause_on_localization_correction_ && correction_active_) ||
      (waiting_for_cloud_ && stamp <= correction_resume_stamp_))
    {
      return;
    }
    // Without the memory frame this cloud is not remembered; earlier cells keep
    // their expiry.
    if (localization_memory_gate_.enabled() && memory_frame_available) {
      if (memory_clearing_topic_.empty()) {
        memory_.clearSeenThrough(memory_points, memory_robot_pose);
      }
      memory_.observe(memory_points, memory_robot_pose, now.seconds());
    }
    std::vector<MemoryCell> reported;
    reported.reserve(cells.size());
    for (const auto & cell : cells) {
      reported.push_back({cell.x, cell.y});
    }
    hold_.observe(reported, now.seconds());
    current_cells_ = std::move(cells);
    last_cloud_stamp_ = stamp;
    have_current_cloud_ = true;
    current_ = true;
    if (waiting_for_cloud_) {
      fresh_cloud_update_pending_ = true;
    }
    RCLCPP_DEBUG_THROTTLE(logger_, *clock_, 5000,
      "Transient obstacle cloud accepted on %s: %zu cells, age=%.3f s, frame=%s",
      topic_.c_str(), current_cells_.size(), age, message->header.frame_id.c_str());
  } catch (const tf2::TransformException & error) {
    current_ = false;
    RCLCPP_WARN_THROTTLE(logger_, *clock_, 2000,
      "Transient obstacle cloud dropped: %s", error.what());
  } catch (const std::exception & error) {
    current_ = false;
    RCLCPP_WARN_THROTTLE(logger_, *clock_, 2000,
      "Transient obstacle cloud dropped: %s", error.what());
  }
}

bool TransientObstacleLayer::toMemoryFrame(
  const sensor_msgs::msg::PointCloud2 & input, std::vector<MemoryPoint> & points,
  RobotPose & robot)
{
  try {
    const auto stamp = tf2_ros::fromMsg(input.header.stamp);
    const auto pose = tf_->lookupTransform(memory_frame_, robot_frame_, stamp, kTransformWait);
    sensor_msgs::msg::PointCloud2 cloud;
    tf2::doTransform(input, cloud,
      tf_->lookupTransform(memory_frame_, input.header.frame_id, stamp, kTransformWait));
    const auto & q = pose.transform.rotation;
    robot = {
      pose.transform.translation.x, pose.transform.translation.y,
      std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z)),
      pose.transform.translation.z};
    points.reserve(cloud.width * cloud.height);
    sensor_msgs::PointCloud2ConstIterator<float> x_it(cloud, "x");
    sensor_msgs::PointCloud2ConstIterator<float> y_it(cloud, "y");
    sensor_msgs::PointCloud2ConstIterator<float> z_it(cloud, "z");
    for (; x_it != x_it.end(); ++x_it, ++y_it, ++z_it) {
      if (std::isfinite(*x_it) && std::isfinite(*y_it) && std::isfinite(*z_it)) {
        points.push_back({*x_it, *y_it, *z_it});
      }
    }
    return true;
  } catch (const tf2::TransformException & error) {
    RCLCPP_WARN_THROTTLE(logger_, *clock_, 2000,
      "Obstacle memory frame transform unavailable: %s", error.what());
    return false;
  }
}

// Rays of the full LiDAR cloud, walls and floor included, clear what memory
// holds; only the obstacle cloud adds to it.
void TransientObstacleLayer::clearingCallback(
  const sensor_msgs::msg::PointCloud2::SharedPtr message)
{
  auto node = node_.lock();
  if (!node) {
    return;
  }
  const rclcpp::Time stamp(message->header.stamp, node->now().get_clock_type());
  const double age = (node->now() - stamp).seconds();
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!localization_memory_gate_.enabled() ||
      (pause_on_localization_correction_ && correction_active_) ||
      stamp.nanoseconds() <= 0 || age < -0.10 || age > max_cloud_age_)
    {
      return;
    }
  }
  std::vector<MemoryPoint> rays;
  RobotPose robot{};
  if (!toMemoryFrame(*message, rays, robot)) {
    return;
  }
  std::lock_guard<std::mutex> lock(mutex_);
  if (pause_on_localization_correction_ && correction_active_) {
    return;
  }
  memory_.clearSeenThrough(rays, robot);
}

// Only an explicit zero-depth spherical sample can enter here. Missing XYZ
// points, dropped packets and points removed by filtering cannot clear memory.
void TransientObstacleLayer::noReturnClearingCallback(
  const sensor_msgs::msg::PointCloud2::SharedPtr message)
{
  auto node = node_.lock();
  if (!node || message->width * message->height == 0) {return;}
  const rclcpp::Time stamp(message->header.stamp, node->now().get_clock_type());
  const double age = (node->now() - stamp).seconds();
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!localization_memory_gate_.enabled() || correction_active_ || waiting_for_cloud_ ||
      stamp.nanoseconds() <= 0 || age < -0.10 || age > max_cloud_age_ ||
      stamp < last_cloud_stamp_)
    {
      return;
    }
  }
  try {
    const auto tr = tf_->lookupTransform(memory_frame_, message->header.frame_id,
      tf2_ros::fromMsg(message->header.stamp), kTransformWait);
    const auto pose = tf_->lookupTransform(memory_frame_, robot_frame_,
      tf2_ros::fromMsg(message->header.stamp), kTransformWait);
    const auto & q = tr.transform.rotation;
    const auto & t = tr.transform.translation;
    const tf2::Transform transform(tf2::Quaternion(q.x, q.y, q.z, q.w),
      tf2::Vector3(t.x, t.y, t.z));
    sensor_msgs::PointCloud2ConstIterator<float> x(*message, "x"), y(*message, "y"), z(*message, "z");
    sensor_msgs::PointCloud2ConstIterator<float> ox(*message, "origin_x"), oy(*message, "origin_y"), oz(*message, "origin_z");
    std::vector<MemoryRay> rays;
    rays.reserve(message->width * message->height);
    for (; x != x.end(); ++x, ++y, ++z, ++ox, ++oy, ++oz) {
      if (!std::isfinite(*x) || !std::isfinite(*y) || !std::isfinite(*z) ||
        !std::isfinite(*ox) || !std::isfinite(*oy) || !std::isfinite(*oz)) {continue;}
      const auto origin = transform * tf2::Vector3(*ox, *oy, *oz);
      const auto end = transform * tf2::Vector3(*x, *y, *z);
      rays.push_back({{origin.x(), origin.y(), origin.z()}, {end.x(), end.y(), end.z()}});
    }
    std::lock_guard<std::mutex> lock(mutex_);
    if (correction_active_ || waiting_for_cloud_ || stamp < last_cloud_stamp_) {return;}
    const size_t before = memory_.size();
    memory_.clearExplicitRays(rays, pose.transform.translation.z + memory_params_.clear_min_height);
    const size_t after = memory_.size();
    RCLCPP_INFO_THROTTLE(logger_, *clock_, 2000,
      "No-return memory clearing: beams=%zu removed=%zu remaining=%zu", rays.size(), before - after, after);
  } catch (const std::exception & error) {
    RCLCPP_WARN_THROTTLE(logger_, *clock_, 2000,
      "No-return evidence rejected: %s", error.what());
  }
}

void TransientObstacleLayer::correctionRequestCallback(
  const std_msgs::msg::String::SharedPtr message)
{
  const auto separator = message->data.find(':');
  if (separator == std::string::npos) {
    return;
  }
  int sequence = 0;
  try {
    sequence = std::stoi(message->data.substr(separator + 1));
  } catch (const std::exception &) {
    return;
  }
  const std::string phase = message->data.substr(0, separator);
  if (sequence <= 0 || (phase != "start" && phase != "resume")) {
    return;
  }
  auto node = node_.lock();
  if (!node) {
    return;
  }
  std::lock_guard<std::mutex> lock(mutex_);
  if (!pause_on_localization_correction_) {
    return;
  }
  if (phase == "start") {
    if (sequence < correction_sequence_ ||
      (sequence == correction_sequence_ && !correction_active_))
    {
      return;
    }
    if (sequence == correction_sequence_ && correction_active_) {
      if (waiting_for_clear_update_) {
        return;
      }
      std_msgs::msg::String status;
      status.data = "paused:" + std::to_string(sequence);
      correction_status_publisher_->publish(status);
      return;
    }
    correction_sequence_ = sequence;
    correction_active_ = true;
    waiting_for_clear_update_ = true;
    waiting_for_cloud_ = false;
    fresh_cloud_update_pending_ = false;
  } else {
    if (sequence != correction_sequence_) {
      return;
    }
    if (!correction_active_ && waiting_for_cloud_) {
      std_msgs::msg::String status;
      status.data = "waiting_for_cloud:" + std::to_string(sequence);
      correction_status_publisher_->publish(status);
      return;
    }
    if (!correction_active_ || waiting_for_clear_update_) {
      return;
    }
    correction_active_ = false;
    waiting_for_cloud_ = true;
    fresh_cloud_update_pending_ = false;
    correction_resume_stamp_ = node->now();
  }
  if (phase == "start") {
    current_cells_.clear();
    remembered_cells_.clear();
    memory_.clear();
    hold_.clear();
    held_cells_.clear();
    have_current_cloud_ = false;
    last_cloud_stamp_ = rclcpp::Time(0, 0, RCL_ROS_TIME);
    current_ = false;
  }
  std_msgs::msg::String status;
  if (correction_active_) {
    RCLCPP_INFO(
      logger_, "Global obstacle layer clearing costmap before pausing correction %d", sequence);
  } else {
    status.data = "waiting_for_cloud:" + std::to_string(sequence);
    RCLCPP_INFO(logger_, "Global obstacle layer awaiting fresh cloud after correction %d", sequence);
    correction_status_publisher_->publish(status);
  }
}

void TransientObstacleLayer::localizationStateCallback(
  const std_msgs::msg::String::SharedPtr message)
{
  std::lock_guard<std::mutex> lock(mutex_);
  const bool was_enabled = localization_memory_gate_.enabled();
  if (localization_memory_gate_.observe(message->data) && !was_enabled) {
    memory_.clear();
    remembered_cells_.clear();
    RCLCPP_INFO(
      logger_, "Obstacle memory enabled after verified localization state: %s",
      message->data.c_str());
  }
}

void TransientObstacleLayer::updateBounds(
  double robot_x, double robot_y, double, double * min_x, double * min_y,
  double * max_x, double * max_y)
{
  if (!enabled_) {
    return;
  }
  std::lock_guard<std::mutex> lock(mutex_);
  auto * master = layered_costmap_->getCostmap();
  if (master->getOriginX() != getOriginX() || master->getOriginY() != getOriginY()) {
    updateOrigin(master->getOriginX(), master->getOriginY());
  }
  const bool stale = !have_current_cloud_ ||
    (node_.lock()->now() - last_cloud_stamp_).seconds() > cloud_timeout_;
  const double now = node_.lock()->now().seconds();
  if (localization_memory_gate_.enabled()) {
    memory_.expire(now);
    remembered_cells_.clear();
    const auto remembered_in_memory_frame = memory_.remembered();
    if (memory_frame_ == layered_costmap_->getGlobalFrameID()) {
      remembered_cells_ = remembered_in_memory_frame;
    } else {
      try {
        const auto transform = tf_->lookupTransform(
          layered_costmap_->getGlobalFrameID(), memory_frame_, tf2::TimePointZero);
        const auto & q = transform.transform.rotation;
        const RobotPose frame_transform{
          transform.transform.translation.x, transform.transform.translation.y,
          std::atan2(2.0 * (q.w * q.z + q.x * q.y),
            1.0 - 2.0 * (q.y * q.y + q.z * q.z))};
        remembered_cells_.reserve(remembered_in_memory_frame.size());
        for (const auto & cell : remembered_in_memory_frame) {
          remembered_cells_.push_back(transformMemoryCell(cell, frame_transform));
        }
      } catch (const tf2::TransformException & error) {
        RCLCPP_WARN_THROTTLE(logger_, *clock_, 2000,
          "Obstacle memory projection unavailable: %s", error.what());
      }
    }
  } else {
    memory_.clear();
    remembered_cells_.clear();
  }
  if (stale) {
    current_cells_.clear();
  }
  // A cell missing from the latest cloud stays drawn until it has been gone for
  // hold_duration, so one sparse scan does not make a real obstacle blink.
  held_cells_ = hold_.held(now);
  const double padding = layered_costmap_->getCostmap()->getResolution();
  // Nav2 skips updateCosts() when every layer reports empty bounds. A correction
  // that starts while this layer has nothing to draw (no recent cloud) must still
  // reach updateCosts() to acknowledge "paused", or the localization smoother
  // waits forever and never applies RTAB-Map's map->odom.
  if (fresh_cloud_update_pending_ || waiting_for_clear_update_) {
    *min_x = std::min(*min_x, robot_x - padding);
    *min_y = std::min(*min_y, robot_y - padding);
    *max_x = std::max(*max_x, robot_x + padding);
    *max_y = std::max(*max_y, robot_y + padding);
  }
  for (const auto & cell : previous_cells_) {
    *min_x = std::min(*min_x, cell.x - padding);
    *min_y = std::min(*min_y, cell.y - padding);
    *max_x = std::max(*max_x, cell.x + padding);
    *max_y = std::max(*max_y, cell.y + padding);
  }
  for (const auto & cell : remembered_cells_) {
    *min_x = std::min(*min_x, cell.x - padding);
    *min_y = std::min(*min_y, cell.y - padding);
    *max_x = std::max(*max_x, cell.x + padding);
    *max_y = std::max(*max_y, cell.y + padding);
  }
  for (const auto & cell : held_cells_) {
    *min_x = std::min(*min_x, cell.x - padding);
    *min_y = std::min(*min_y, cell.y - padding);
    *max_x = std::max(*max_x, cell.x + padding);
    *max_y = std::max(*max_y, cell.y + padding);
  }
  for (const auto & cell : current_cells_) {
    *min_x = std::min(*min_x, cell.x - padding);
    *min_y = std::min(*min_y, cell.y - padding);
    *max_x = std::max(*max_x, cell.x + padding);
    *max_y = std::max(*max_y, cell.y + padding);
  }
}

void TransientObstacleLayer::updateCosts(
  nav2_costmap_2d::Costmap2D & master_grid,
  int min_i, int min_j, int max_i, int max_j)
{
  if (!enabled_) {
    return;
  }
  std::lock_guard<std::mutex> lock(mutex_);
  resetMaps();
  for (const auto & cell : current_cells_) {
    unsigned int mx, my;
    if (!worldToMap(cell.x, cell.y, mx, my) ||
      static_cast<int>(mx) < min_i || static_cast<int>(mx) >= max_i ||
      static_cast<int>(my) < min_j || static_cast<int>(my) >= max_j)
    {
      continue;
    }
    setCost(mx, my, obstacle_cost_);
  }
  for (const auto * cells : {&remembered_cells_, &held_cells_}) {
    for (const auto & cell : *cells) {
      unsigned int mx, my;
      if (!worldToMap(cell.x, cell.y, mx, my) ||
        static_cast<int>(mx) < min_i || static_cast<int>(mx) >= max_i ||
        static_cast<int>(my) < min_j || static_cast<int>(my) >= max_j)
      {
        continue;
      }
      setCost(mx, my, obstacle_cost_);
    }
  }
  updateWithMax(master_grid, min_i, min_j, max_i, max_j);
  previous_cells_ = current_cells_;
  for (const auto * cells : {&remembered_cells_, &held_cells_}) {
    for (const auto & cell : *cells) {
      previous_cells_.push_back({cell.x, cell.y});
    }
  }
  current_ = true;
  if (correction_active_ && waiting_for_clear_update_ && correction_status_publisher_) {
    waiting_for_clear_update_ = false;
    std_msgs::msg::String status;
    status.data = "paused:" + std::to_string(correction_sequence_);
    correction_status_publisher_->publish(status);
    RCLCPP_INFO(
      logger_, "Global obstacle layer cleared its costmap for correction %d",
      correction_sequence_);
  }
  if (waiting_for_cloud_ && fresh_cloud_update_pending_ && correction_status_publisher_) {
    waiting_for_cloud_ = false;
    fresh_cloud_update_pending_ = false;
    std_msgs::msg::String status;
    status.data = "ready:" + std::to_string(correction_sequence_);
    correction_status_publisher_->publish(status);
    RCLCPP_INFO(
      logger_, "Global obstacle layer applied a fresh cloud for correction %d",
      correction_sequence_);
  }
}

}  // namespace transient_obstacle_layer

PLUGINLIB_EXPORT_CLASS(
  transient_obstacle_layer::TransientObstacleLayer,
  nav2_costmap_2d::Layer)
