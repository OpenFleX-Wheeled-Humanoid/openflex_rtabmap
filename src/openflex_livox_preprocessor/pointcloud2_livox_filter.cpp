#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <functional>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include "openflex_livox_preprocessor/livox_tag_filter.hpp"
#include "openflex_livox_preprocessor/reflection_noise_filter.hpp"
#include "pcl/point_cloud.h"
#include "pcl/point_types.h"
#include "rclcpp/rclcpp.hpp"
#include "rtabmap/core/util3d_filtering.h"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "sensor_msgs/msg/point_field.hpp"

namespace openflex_livox_preprocessor
{

class PointCloud2LivoxFilter : public rclcpp::Node
{
public:
  PointCloud2LivoxFilter()
  : Node("pointcloud2_livox_filter")
  {
    input_topic_ = declare_parameter<std::string>("input_topic", "/livox/lidar");
    output_topic_ = declare_parameter<std::string>("output_topic", "/livox/lidar_filtered");
    reflection_filter_enabled_ = declare_parameter<bool>(
      "reflection_noise_filter_enabled", false);
    tag_filter_enabled_ = declare_parameter<bool>("livox_tag_filter_enabled", true);
    radius_filter_enabled_ = declare_parameter<bool>("radius_filter_enabled", true);
    radius_filter_radius_ = declare_parameter<double>("radius_filter_radius", 0.05);
    radius_filter_min_neighbors_ = declare_parameter<int>("radius_filter_min_neighbors", 2);

    if (radius_filter_enabled_ &&
      (radius_filter_radius_ <= 0.0 || radius_filter_min_neighbors_ <= 0))
    {
      throw std::invalid_argument("Enabled radius filter requires a positive radius and neighbor count");
    }

    publisher_ = create_publisher<sensor_msgs::msg::PointCloud2>(
      output_topic_, rclcpp::SensorDataQoS().keep_last(2));
    subscription_ = create_subscription<sensor_msgs::msg::PointCloud2>(
      input_topic_, rclcpp::SensorDataQoS().keep_last(2),
      std::bind(&PointCloud2LivoxFilter::on_cloud, this, std::placeholders::_1));

    RCLCPP_INFO(
      get_logger(), "Filtering %s -> %s (reflection=%s, Livox tag=%s, radius=%s %.3fm/%d)",
      input_topic_.c_str(), output_topic_.c_str(),
      reflection_filter_enabled_ ? "on" : "off", tag_filter_enabled_ ? "on" : "off",
      radius_filter_enabled_ ? "on" : "off", radius_filter_radius_, radius_filter_min_neighbors_);
  }

private:
  struct PointFields
  {
    uint32_t x{};
    uint32_t y{};
    uint32_t z{};
    int32_t tag{-1};
  };

  static const sensor_msgs::msg::PointField * find_field(
    const sensor_msgs::msg::PointCloud2 & cloud, const std::string & name)
  {
    const auto found = std::find_if(
      cloud.fields.begin(), cloud.fields.end(), [&name](const auto & field) {
        return field.name == name;
      });
    return found == cloud.fields.end() ? nullptr : &*found;
  }

  static bool read_float(
    const uint8_t * record, uint32_t point_step, uint32_t offset, float & value)
  {
    if (offset > point_step || sizeof(float) > point_step - offset) {
      return false;
    }
    std::memcpy(&value, record + offset, sizeof(float));
    return true;
  }

  bool fields_for(
    const sensor_msgs::msg::PointCloud2 & cloud, PointFields & fields)
  {
    const auto * x = find_field(cloud, "x");
    const auto * y = find_field(cloud, "y");
    const auto * z = find_field(cloud, "z");
    const auto * tag = find_field(cloud, "tag");
    if (x == nullptr || y == nullptr || z == nullptr ||
      x->datatype != sensor_msgs::msg::PointField::FLOAT32 ||
      y->datatype != sensor_msgs::msg::PointField::FLOAT32 ||
      z->datatype != sensor_msgs::msg::PointField::FLOAT32)
    {
      RCLCPP_ERROR_THROTTLE(
        get_logger(), *get_clock(), 5000,
        "Input cloud must contain FLOAT32 x/y/z fields");
      return false;
    }
    fields.x = x->offset;
    fields.y = y->offset;
    fields.z = z->offset;
    if (tag != nullptr && tag->datatype == sensor_msgs::msg::PointField::UINT8) {
      fields.tag = static_cast<int32_t>(tag->offset);
    } else if (tag_filter_enabled_) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 10000,
        "Input cloud has no UINT8 tag field; Livox tag filtering is skipped");
    }
    return true;
  }

  static const uint8_t * record_at(
    const sensor_msgs::msg::PointCloud2 & cloud, std::size_t index)
  {
    const auto row = index / cloud.width;
    const auto column = index % cloud.width;
    return cloud.data.data() + row * cloud.row_step + column * cloud.point_step;
  }

  void on_cloud(const sensor_msgs::msg::PointCloud2::ConstSharedPtr cloud)
  {
    if (cloud->width == 0 || cloud->height == 0 || cloud->point_step == 0 ||
      cloud->row_step < cloud->width * cloud->point_step ||
      cloud->data.size() < static_cast<std::size_t>(cloud->row_step) * cloud->height)
    {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "Ignoring malformed PointCloud2 input");
      return;
    }

    PointFields fields;
    if (!fields_for(*cloud, fields)) {
      return;
    }

    const std::size_t point_count = static_cast<std::size_t>(cloud->width) * cloud->height;
    std::vector<uint32_t> original_indices;
    std::vector<reflection_noise_filter::PointXYZ> points;
    original_indices.reserve(point_count);
    points.reserve(point_count);
    for (std::size_t index = 0; index < point_count; ++index) {
      const auto * record = record_at(*cloud, index);
      float x = 0.0F;
      float y = 0.0F;
      float z = 0.0F;
      if (!read_float(record, cloud->point_step, fields.x, x) ||
        !read_float(record, cloud->point_step, fields.y, y) ||
        !read_float(record, cloud->point_step, fields.z, z) ||
        !std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z))
      {
        continue;
      }
      original_indices.push_back(static_cast<uint32_t>(index));
      points.push_back({x, y, z});
    }

    if (reflection_filter_enabled_ && !points.empty()) {
      const auto reflection_result = reflection_noise_filter::filter_reflection_noise(points);
      std::vector<uint32_t> filtered_indices;
      std::vector<reflection_noise_filter::PointXYZ> filtered_points;
      filtered_indices.reserve(points.size());
      filtered_points.reserve(points.size());
      for (std::size_t index = 0; index < points.size(); ++index) {
        if (reflection_result.keep_mask[index]) {
          filtered_indices.push_back(original_indices[index]);
          filtered_points.push_back(points[index]);
        }
      }
      original_indices = std::move(filtered_indices);
      points = std::move(filtered_points);
    }

    if (tag_filter_enabled_ && fields.tag >= 0) {
      std::vector<uint32_t> filtered_indices;
      std::vector<reflection_noise_filter::PointXYZ> filtered_points;
      filtered_indices.reserve(points.size());
      filtered_points.reserve(points.size());
      for (std::size_t index = 0; index < points.size(); ++index) {
        const auto * record = record_at(*cloud, original_indices[index]);
        if (livox_tag_is_usable(record[fields.tag])) {
          filtered_indices.push_back(original_indices[index]);
          filtered_points.push_back(points[index]);
        }
      }
      original_indices = std::move(filtered_indices);
      points = std::move(filtered_points);
    }

    if (radius_filter_enabled_ && !points.empty()) {
      auto pcl_cloud = pcl::PointCloud<pcl::PointXYZ>::Ptr(new pcl::PointCloud<pcl::PointXYZ>);
      pcl_cloud->points.reserve(points.size());
      for (const auto & point : points) {
        pcl_cloud->points.emplace_back(
          static_cast<float>(point.x), static_cast<float>(point.y),
          static_cast<float>(point.z));
      }
      pcl_cloud->width = static_cast<uint32_t>(pcl_cloud->points.size());
      pcl_cloud->height = 1;
      pcl_cloud->is_dense = true;
      const auto kept = rtabmap::util3d::radiusFiltering(
        pcl_cloud, static_cast<float>(radius_filter_radius_), radius_filter_min_neighbors_);
      std::vector<uint32_t> filtered_indices;
      filtered_indices.reserve(kept->size());
      for (const int index : *kept) {
        if (index >= 0 && static_cast<std::size_t>(index) < original_indices.size()) {
          filtered_indices.push_back(original_indices[static_cast<std::size_t>(index)]);
        }
      }
      original_indices = std::move(filtered_indices);
    }

    auto output = *cloud;
    output.height = 1;
    output.width = static_cast<uint32_t>(original_indices.size());
    output.row_step = output.width * output.point_step;
    output.data.clear();
    output.data.reserve(static_cast<std::size_t>(output.row_step));
    for (const uint32_t index : original_indices) {
      const auto * record = record_at(*cloud, index);
      output.data.insert(output.data.end(), record, record + cloud->point_step);
    }
    output.is_dense = true;
    publisher_->publish(output);
    RCLCPP_INFO_THROTTLE(
      get_logger(), *get_clock(), 2000, "Livox PointCloud2 filter retained %zu/%zu points",
      original_indices.size(), point_count);
  }

  std::string input_topic_;
  std::string output_topic_;
  bool reflection_filter_enabled_{};
  bool tag_filter_enabled_{};
  bool radius_filter_enabled_{};
  double radius_filter_radius_{};
  int radius_filter_min_neighbors_{};
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr publisher_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr subscription_;
};

}  // namespace openflex_livox_preprocessor

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<openflex_livox_preprocessor::PointCloud2LivoxFilter>());
  rclcpp::shutdown();
  return 0;
}
