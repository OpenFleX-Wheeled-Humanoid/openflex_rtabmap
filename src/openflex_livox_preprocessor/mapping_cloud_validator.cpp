#include <algorithm>
#include <cmath>
#include <cstdint>
#include <deque>
#include <functional>
#include <limits>
#include <stdexcept>
#include <string>
#include <unordered_set>
#include <utility>
#include <vector>

#include "geometry_msgs/msg/transform_stamped.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "sensor_msgs/point_cloud2_iterator.hpp"
#include "tf2/LinearMath/Quaternion.h"
#include "tf2/LinearMath/Transform.h"
#include "tf2/LinearMath/Vector3.h"
#include "tf2/exceptions.h"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"

namespace openflex_livox_preprocessor
{

struct Voxel
{
  int x;
  int y;
  int z;

  bool operator==(const Voxel & other) const
  {
    return x == other.x && y == other.y && z == other.z;
  }
};

struct VoxelHash
{
  std::size_t operator()(const Voxel & voxel) const
  {
    const auto hx = std::hash<int>{}(voxel.x);
    const auto hy = std::hash<int>{}(voxel.y);
    const auto hz = std::hash<int>{}(voxel.z);
    return hx ^ (hy << 1U) ^ (hz << 2U);
  }
};

class MappingCloudValidator : public rclcpp::Node
{
public:
  MappingCloudValidator()
  : Node("rtabmap_mapping_cloud_validator"),
    tf_buffer_(get_clock()),
    tf_listener_(tf_buffer_)
  {
    input_topic_ = declare_parameter<std::string>(
      "input_topic", "/rtabmap/scan_cloud_filtered");
    output_topic_ = declare_parameter<std::string>(
      "output_topic", "/rtabmap/scan_cloud");
    target_frame_ = declare_parameter<std::string>("target_frame", "odom");
    fallback_input_frame_ = declare_parameter<std::string>(
      "fallback_input_frame", "base_link");
    history_size_ = std::max(
      1, static_cast<int>(declare_parameter<int>("history_size", 5)));
    min_hits_ = std::clamp(
      static_cast<int>(declare_parameter<int>("min_hits", 2)), 1, history_size_);
    voxel_size_ = declare_parameter<double>("voxel_size", 0.10);
    // Temporal confirmation only within this range of the sensor (given in the
    // input frame); farther returns pass unchanged. 0 confirms everything.
    filter_max_range_ = declare_parameter<double>("filter_max_range", 0.0);
    range_origin_ = tf2::Vector3(
      declare_parameter<double>("range_origin_x", 0.0),
      declare_parameter<double>("range_origin_y", 0.0),
      declare_parameter<double>("range_origin_z", 0.0));
    transform_timeout_sec_ = std::max(
      0.0, declare_parameter<double>("transform_timeout", 0.05));
    clear_on_transform_failure_ = declare_parameter<bool>(
      "clear_on_transform_failure", true);
    qos_depth_ = std::max(
      1, static_cast<int>(declare_parameter<int>("qos_depth", 2)));

    if (voxel_size_ <= 0.0) {
      throw std::invalid_argument("mapping validator voxel_size must be positive");
    }

    const auto qos = rclcpp::SensorDataQoS().keep_last(qos_depth_);
    publisher_ = create_publisher<sensor_msgs::msg::PointCloud2>(output_topic_, qos);
    subscription_ = create_subscription<sensor_msgs::msg::PointCloud2>(
      input_topic_, qos,
      std::bind(&MappingCloudValidator::on_cloud, this, std::placeholders::_1));

    RCLCPP_INFO(
      get_logger(),
      "Mapping cloud confirmation: %s -> %s, frame=%s, window=%d hits=%d voxel=%.3f m",
      input_topic_.c_str(), output_topic_.c_str(), target_frame_.c_str(),
      history_size_, min_hits_, voxel_size_);
  }

private:
  struct CurrentPoint
  {
    std::size_t index;
    Voxel voxel;
  };

  static tf2::Transform to_tf(const geometry_msgs::msg::TransformStamped & message)
  {
    const auto & rotation = message.transform.rotation;
    const auto & translation = message.transform.translation;
    tf2::Quaternion quaternion(rotation.x, rotation.y, rotation.z, rotation.w);
    quaternion.normalize();
    return tf2::Transform(
      quaternion, tf2::Vector3(translation.x, translation.y, translation.z));
  }

  Voxel voxel_for(const tf2::Vector3 & point) const
  {
    return {
      static_cast<int>(std::floor(point.x() / voxel_size_)),
      static_cast<int>(std::floor(point.y() / voxel_size_)),
      static_cast<int>(std::floor(point.z() / voxel_size_))};
  }

  void clear_history()
  {
    history_.clear();
  }

  void publish_selected(
    const sensor_msgs::msg::PointCloud2 & input,
    const std::vector<std::size_t> & selected_indices)
  {
    sensor_msgs::msg::PointCloud2 output = input;
    output.height = 1;
    output.width = static_cast<uint32_t>(selected_indices.size());
    output.row_step = output.point_step * output.width;
    output.data.clear();
    output.data.reserve(static_cast<std::size_t>(output.row_step));

    const auto input_width = static_cast<std::size_t>(input.width);
    for (const auto index : selected_indices) {
      const auto row = input_width == 0U ? 0U : index / input_width;
      const auto column = input_width == 0U ? 0U : index % input_width;
      const auto offset = row * input.row_step + column * input.point_step;
      const auto end = offset + input.point_step;
      if (end > input.data.size()) {
        continue;
      }
      output.data.insert(output.data.end(), input.data.begin() + offset, input.data.begin() + end);
    }
    output.width = static_cast<uint32_t>(output.data.size() / output.point_step);
    output.row_step = output.point_step * output.width;
    publisher_->publish(std::move(output));
  }

  void on_cloud(const sensor_msgs::msg::PointCloud2::SharedPtr message)
  {
    if (message->point_step == 0 || message->width == 0 || message->height == 0) {
      clear_history();
      publish_selected(*message, {});
      return;
    }

    const auto source_frame = message->header.frame_id.empty() ?
      fallback_input_frame_ : message->header.frame_id;
    tf2::Transform target_from_source;
    try {
      const auto transform = tf_buffer_.lookupTransform(
        target_frame_, source_frame, rclcpp::Time(message->header.stamp),
        tf2::durationFromSec(transform_timeout_sec_));
      target_from_source = to_tf(transform);
    } catch (const tf2::TransformException & error) {
      if (clear_on_transform_failure_) {
        clear_history();
      }
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 2000,
        "Dropping mapping confirmation frame: no transform %s <- %s: %s",
        target_frame_.c_str(), source_frame.c_str(), error.what());
      return;
    }

    const std::size_t point_count = static_cast<std::size_t>(message->width) * message->height;
    std::unordered_set<Voxel, VoxelHash> current_voxels;
    current_voxels.reserve(point_count);
    std::vector<CurrentPoint> current_points;
    current_points.reserve(point_count);
    std::vector<std::size_t> selected_indices;
    selected_indices.reserve(point_count);

    sensor_msgs::PointCloud2ConstIterator<float> x_it(*message, "x");
    sensor_msgs::PointCloud2ConstIterator<float> y_it(*message, "y");
    sensor_msgs::PointCloud2ConstIterator<float> z_it(*message, "z");
    for (std::size_t index = 0; index < point_count; ++index, ++x_it, ++y_it, ++z_it) {
      const tf2::Vector3 source_point(*x_it, *y_it, *z_it);
      if (!std::isfinite(source_point.x()) ||
        !std::isfinite(source_point.y()) || !std::isfinite(source_point.z()))
      {
        continue;
      }
      const auto voxel = voxel_for(target_from_source * source_point);
      current_voxels.insert(voxel);
      if (filter_max_range_ > 0.0 &&
        (source_point - range_origin_).length() > filter_max_range_)
      {
        selected_indices.push_back(index);   // beyond the filter range: kept as received
        continue;
      }
      current_points.push_back({index, voxel});
    }

    while (static_cast<int>(history_.size()) >= history_size_) {
      history_.pop_front();
    }
    history_.push_back(std::move(current_voxels));

    for (const auto & point : current_points) {
      int hits = 0;
      for (const auto & frame : history_) {
        if (frame.count(point.voxel) != 0U) {
          ++hits;
        }
      }
      if (hits >= min_hits_) {
        selected_indices.push_back(point.index);
      }
    }
    std::sort(selected_indices.begin(), selected_indices.end());

    publish_selected(*message, selected_indices);
  }

  std::string input_topic_;
  std::string output_topic_;
  std::string target_frame_;
  std::string fallback_input_frame_;
  int history_size_{};
  int min_hits_{};
  double voxel_size_{};
  double filter_max_range_{};
  tf2::Vector3 range_origin_{0.0, 0.0, 0.0};
  double transform_timeout_sec_{};
  bool clear_on_transform_failure_{};
  int qos_depth_{};
  std::deque<std::unordered_set<Voxel, VoxelHash>> history_;
  tf2_ros::Buffer tf_buffer_;
  tf2_ros::TransformListener tf_listener_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr subscription_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr publisher_;
};

}  // namespace openflex_livox_preprocessor

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<openflex_livox_preprocessor::MappingCloudValidator>());
  rclcpp::shutdown();
  return 0;
}
