#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstdint>
#include <deque>
#include <filesystem>
#include <fstream>
#include <functional>
#include <limits>
#include <memory>
#include <map>
#include <mutex>
#include <stdexcept>
#include <string>
#include <thread>
#include <unordered_set>
#include <utility>
#include <vector>

#include "geometry_msgs/msg/transform_stamped.hpp"
#include "livox_ros_driver2/msg/custom_msg.hpp"
#include "openflex_livox_preprocessor/adaptive_radius_filter.hpp"
#include "openflex_livox_preprocessor/livox_tag_filter.hpp"
#include "openflex_livox_preprocessor/reflection_noise_filter.hpp"
#include "pcl/point_cloud.h"
#include "pcl/point_types.h"
#include "rclcpp/rclcpp.hpp"
#include "rtabmap/core/util3d_filtering.h"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "sensor_msgs/point_cloud2_iterator.hpp"
#include "std_msgs/msg/string.hpp"
#include "tf2/LinearMath/Quaternion.h"
#include "tf2/LinearMath/Vector3.h"
#include "tf2/exceptions.h"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"

namespace openflex_livox_preprocessor
{

constexpr double kPi = 3.14159265358979323846;

struct RigidTransform
{
  tf2::Quaternion rotation;
  tf2::Vector3 translation;

  tf2::Vector3 apply(const tf2::Vector3 & point) const
  {
    return tf2::quatRotate(rotation, point) + translation;
  }
};

struct OutputPoint
{
  tf2::Vector3 position;
  float intensity;
  float time;
  uint8_t tag;
  uint8_t line;
  double source_range;
};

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

class LivoxPreprocessor : public rclcpp::Node
{
public:
  explicit LivoxPreprocessor(const rclcpp::NodeOptions & options = rclcpp::NodeOptions())
  : Node("rtabmap_livox_preprocessor", options),
    tf_buffer_(this->get_clock()),
    tf_listener_(tf_buffer_)
  {
    input_topic_ = declare_parameter<std::string>("input_topic", "/livox/lidar");
    mapping_output_topic_ = declare_parameter<std::string>(
      "mapping_output_topic", "/rtabmap/scan_cloud");
    safety_output_topic_ = declare_parameter<std::string>(
      "safety_output_topic", "/rtabmap/livox_safety");
    output_frame_ = declare_parameter<std::string>("output_frame", "base_link");
    deskew_fixed_frame_ = declare_parameter<std::string>("deskew_fixed_frame", "base_link");
    stamp_at_reception_ = declare_parameter<bool>("stamp_at_reception", true);
    publish_mapping_ = declare_parameter<bool>("publish_mapping", true);
    publish_safety_ = declare_parameter<bool>("publish_safety", true);
    transform_timeout_sec_ = declare_parameter<double>("transform_timeout", 0.05);
    input_queue_size_ = static_cast<int>(std::max<int64_t>(
      1, declare_parameter<int>("input_queue_size", 2)));

    mapping_min_range_ = declare_parameter<double>("mapping_min_range", 0.0);
    mapping_min_height_ = declare_parameter<double>("mapping_min_height", -1.0);
    mapping_max_height_ = declare_parameter<double>("mapping_max_height", 3.0);
    mapping_max_range_ = declare_parameter<double>("mapping_max_range", 12.0);
    mapping_voxel_size_ = declare_parameter<double>("mapping_voxel_size", 0.10);
    mapping_min_neighbor_voxels_ = declare_parameter<int>("mapping_min_neighbor_voxels", 1);
    mapping_wedge_enabled_ = declare_parameter<bool>("mapping_wedge_enabled", true);
    mapping_wedge_front_x_ = declare_parameter<double>("mapping_wedge_front_x", 0.33);
    mapping_wedge_center_y_ = declare_parameter<double>("mapping_wedge_center_y", 0.01);
    mapping_wedge_front_y_min_ = declare_parameter<double>("mapping_wedge_front_y_min", -0.33);
    mapping_wedge_front_y_max_ = declare_parameter<double>("mapping_wedge_front_y_max", 0.34);
    mapping_wedge_min_z_ = declare_parameter<double>("mapping_wedge_min_z", -0.19);
    mapping_wedge_max_z_ = declare_parameter<double>("mapping_wedge_max_z", 1.10);
    mapping_wedge_opening_deg_ = declare_parameter<double>("mapping_wedge_opening_deg", 10.0);
    mapping_wedge_top_opening_deg_ = declare_parameter<double>(
      "mapping_wedge_top_opening_deg", 36.0);

    radius_filter_enabled_ = declare_parameter<bool>("radius_filter_enabled", true);
    radius_filter_radius_ = declare_parameter<double>("radius_filter_radius", 0.05);
    radius_filter_min_neighbors_ = declare_parameter<int>("radius_filter_min_neighbors", 2);
    // Radius grows to range_ratio * sensor range for distant, sparser returns; 0 keeps it fixed.
    radius_filter_range_ratio_ = declare_parameter<double>("radius_filter_range_ratio", 0.0);
    // Closer than this sensor range, near_min_neighbors within the base radius.
    radius_filter_near_range_ = declare_parameter<double>("radius_filter_near_range", 0.0);
    radius_filter_near_min_neighbors_ = declare_parameter<int>(
      "radius_filter_near_min_neighbors", 0);
    // Noise filters (reflection, tag, body wedge, radius, mapping voxel support)
    // act only within this sensor range; farther returns are never removed by
    // them. 0 keeps the legacy behaviour (reflection review to 2 m, the rest
    // everywhere).
    filter_max_range_ = declare_parameter<double>("filter_max_range", 0.0);
    // The reflection review has its own, shorter reach (never beyond filter_max_range).
    reflection_noise_filter_max_range_ = declare_parameter<double>(
      "reflection_noise_filter_max_range", 2.0);
    if (radius_filter_enabled_ &&
      (radius_filter_radius_ <= 0.0 || radius_filter_min_neighbors_ <= 0 ||
      radius_filter_range_ratio_ < 0.0 || radius_filter_near_range_ < 0.0 ||
      radius_filter_near_min_neighbors_ < 0))
    {
      throw std::invalid_argument("Enabled radius filter requires a positive radius and neighbor count");
    }

    safety_min_range_ = declare_parameter<double>("safety_min_range", 0.05);
    tag_filter_enabled_ = declare_parameter<bool>("tag_filter_enabled", true);
    reflection_noise_filter_enabled_ = declare_parameter<bool>(
      "reflection_noise_filter_enabled", false);

    no_return_topic_ = declare_parameter<std::string>(
      "no_return_output_topic", "/rtabmap/livox_no_return_clearing");
    publish_no_return_ = declare_parameter<bool>("publish_no_return_clearing", false);
    const auto qos = rclcpp::SensorDataQoS().keep_last(input_queue_size_);
    if (publish_mapping_) {
      mapping_publisher_ = create_publisher<sensor_msgs::msg::PointCloud2>(mapping_output_topic_, qos);
    }
    if (publish_safety_) {
      safety_publisher_ = create_publisher<sensor_msgs::msg::PointCloud2>(safety_output_topic_, qos);
    }
    if (publish_no_return_) {
      no_return_publisher_ = create_publisher<sensor_msgs::msg::PointCloud2>(no_return_topic_, qos);
      no_return_subscription_ = create_subscription<livox_ros_driver2::msg::CustomMsg>(
        "/livox/no_return_rays", qos,
        [this](livox_ros_driver2::msg::CustomMsg::SharedPtr rays) {
          pending_rays_[rays->timebase] = rays;
          flush_no_return(rays->timebase);
          while (pending_rays_.size() > 4) {pending_rays_.erase(pending_rays_.begin());}
        });
    }
    subscription_ = create_subscription<livox_ros_driver2::msg::CustomMsg>(
      input_topic_, qos,
      std::bind(&LivoxPreprocessor::on_cloud, this, std::placeholders::_1));

    RCLCPP_INFO(
      get_logger(),
      "Native Livox preprocessing: %s -> mapping=%s safety=%s queue=%d fixed=%s output=%s",
      input_topic_.c_str(), mapping_output_topic_.c_str(), safety_output_topic_.c_str(),
      input_queue_size_, deskew_fixed_frame_.c_str(), output_frame_.c_str());
  }

private:
  static RigidTransform to_rigid(const geometry_msgs::msg::TransformStamped & transform)
  {
    const auto & rotation = transform.transform.rotation;
    const auto & translation = transform.transform.translation;
    tf2::Quaternion quaternion(rotation.x, rotation.y, rotation.z, rotation.w);
    quaternion.normalize();
    return {quaternion, tf2::Vector3(translation.x, translation.y, translation.z)};
  }

  // Velocity window used to extrapolate a pose a few milliseconds past the
  // newest buffered transform (see the TF lookups in the cloud callback).
  static constexpr double kExtrapolationVelocityWindowSec = 0.05;

  // Like interpolate(), but ratio may exceed 1 to continue the motion from
  // start to end (slerp/lerp along the same arc and line).
  static RigidTransform extrapolate(
    const RigidTransform & start, const RigidTransform & end, double ratio)
  {
    return {
      start.rotation.slerp(end.rotation, ratio),
      start.translation.lerp(end.translation, ratio)};
  }

  static RigidTransform interpolate(
    const RigidTransform & start, const RigidTransform & end, double ratio)
  {
    ratio = std::clamp(ratio, 0.0, 1.0);
    return {
      start.rotation.slerp(end.rotation, ratio),
      start.translation.lerp(end.translation, ratio)};
  }

  bool within_filter_range(double source_range) const
  {
    return filter_max_range_ <= 0.0 || source_range <= filter_max_range_;
  }

  bool in_mapping_wedge(const tf2::Vector3 & point) const
  {
    if (!mapping_wedge_enabled_) {
      return false;
    }
    const double depth = mapping_wedge_front_x_ - point.x();
    if (point.x() > mapping_wedge_front_x_ || point.z() < mapping_wedge_min_z_) {
      return false;
    }
    const double top = mapping_wedge_max_z_ +
      std::tan(mapping_wedge_top_opening_deg_ * kPi / 180.0) * depth;
    if (point.z() > top) {
      return false;
    }
    const double half_width = (mapping_wedge_front_y_max_ - mapping_wedge_front_y_min_) / 2.0 +
      std::tan(mapping_wedge_opening_deg_ * kPi / 180.0) * depth;
    return std::abs(point.y() - mapping_wedge_center_y_) <= half_width;
  }

  Voxel voxel_for(const tf2::Vector3 & point) const
  {
    return {
      static_cast<int>(std::floor(point.x() / mapping_voxel_size_)),
      static_cast<int>(std::floor(point.y() / mapping_voxel_size_)),
      static_cast<int>(std::floor(point.z() / mapping_voxel_size_))};
  }

  std::vector<OutputPoint> retain_mapping_points(const std::vector<OutputPoint> & candidates) const
  {
    if (mapping_min_neighbor_voxels_ <= 0 || mapping_voxel_size_ <= 0.0 || candidates.empty()) {
      return candidates;
    }
    std::unordered_set<Voxel, VoxelHash> occupied;
    occupied.reserve(candidates.size());
    for (const auto & point : candidates) {
      occupied.insert(voxel_for(point.position));
    }

    // The old Python algorithm evaluates neighbours per point. Evaluate each
    // occupied voxel once, then apply that result to all points in the voxel.
    std::unordered_set<Voxel, VoxelHash> retained_voxels;
    retained_voxels.reserve(occupied.size());
    for (const auto & voxel : occupied) {
      int neighbours = 0;
      for (int dx = -1; dx <= 1; ++dx) {
        for (int dy = -1; dy <= 1; ++dy) {
          for (int dz = -1; dz <= 1; ++dz) {
            if (dx == 0 && dy == 0 && dz == 0) {
              continue;
            }
            if (occupied.count({voxel.x + dx, voxel.y + dy, voxel.z + dz}) != 0U) {
              ++neighbours;
            }
          }
        }
      }
      if (neighbours >= mapping_min_neighbor_voxels_) {
        retained_voxels.insert(voxel);
      }
    }

    std::vector<OutputPoint> retained;
    retained.reserve(candidates.size());
    for (const auto & point : candidates) {
      if (!within_filter_range(point.source_range) ||
        retained_voxels.count(voxel_for(point.position)) != 0U)
      {
        retained.push_back(point);
      }
    }
    return retained;
  }

  static sensor_msgs::msg::PointCloud2 make_cloud(
    const std_msgs::msg::Header & header, const std::vector<OutputPoint> & points)
  {
    sensor_msgs::msg::PointCloud2 output;
    output.header = header;
    output.height = 1;
    output.is_dense = true;
    sensor_msgs::PointCloud2Modifier modifier(output);
    modifier.setPointCloud2Fields(
      7,
      "x", 1, sensor_msgs::msg::PointField::FLOAT32,
      "y", 1, sensor_msgs::msg::PointField::FLOAT32,
      "z", 1, sensor_msgs::msg::PointField::FLOAT32,
      "intensity", 1, sensor_msgs::msg::PointField::FLOAT32,
      "time", 1, sensor_msgs::msg::PointField::FLOAT32,
      "tag", 1, sensor_msgs::msg::PointField::UINT8,
      "line", 1, sensor_msgs::msg::PointField::UINT8);
    modifier.resize(points.size());
    sensor_msgs::PointCloud2Iterator<float> x_it(output, "x");
    sensor_msgs::PointCloud2Iterator<float> y_it(output, "y");
    sensor_msgs::PointCloud2Iterator<float> z_it(output, "z");
    sensor_msgs::PointCloud2Iterator<float> intensity_it(output, "intensity");
    sensor_msgs::PointCloud2Iterator<float> time_it(output, "time");
    sensor_msgs::PointCloud2Iterator<uint8_t> tag_it(output, "tag");
    sensor_msgs::PointCloud2Iterator<uint8_t> line_it(output, "line");
    for (const auto & point : points) {
      *x_it = static_cast<float>(point.position.x());
      *y_it = static_cast<float>(point.position.y());
      *z_it = static_cast<float>(point.position.z());
      *intensity_it = point.intensity;
      *time_it = point.time;
      *tag_it = point.tag;
      *line_it = point.line;
      ++x_it;
      ++y_it;
      ++z_it;
      ++intensity_it;
      ++time_it;
      ++tag_it;
      ++line_it;
    }
    return output;
  }

  static builtin_interfaces::msg::Time to_stamp(const rclcpp::Time & time)
  {
    const int64_t nanoseconds = time.nanoseconds();
    builtin_interfaces::msg::Time stamp;
    stamp.sec = static_cast<int32_t>(nanoseconds / 1000000000LL);
    stamp.nanosec = static_cast<uint32_t>(nanoseconds % 1000000000LL);
    return stamp;
  }

  struct FrameProjection
  {
    rclcpp::Time stamp;
    std::string source_frame;
    double span;
    RigidTransform start, end, output;
  };

  void flush_no_return(uint64_t timebase)
  {
    const auto rays_it = pending_rays_.find(timebase);
    const auto frame_it = projections_.find(timebase);
    if (rays_it == pending_rays_.end() || frame_it == projections_.end()) {return;}
    const auto rays = rays_it->second;
    const auto frame = frame_it->second;
    pending_rays_.erase(rays_it);
    projections_.erase(frame_it);
    // Never restamp a stale/unmatched sample as fresh. Ordinary clouds and
    // clearing beams must use the exact same source frame, scan and deskew.
    if (rays->header.frame_id != frame.source_frame ||
      (now() - frame.stamp).seconds() > 0.45 || now() < frame.stamp)
    {
      return;
    }
    sensor_msgs::msg::PointCloud2 cloud;
    cloud.header.frame_id = output_frame_;
    cloud.header.stamp = to_stamp(frame.stamp);
    cloud.height = 1;
    cloud.is_dense = true;
    sensor_msgs::PointCloud2Modifier modifier(cloud);
    modifier.setPointCloud2Fields(6,
      "x", 1, sensor_msgs::msg::PointField::FLOAT32,
      "y", 1, sensor_msgs::msg::PointField::FLOAT32,
      "z", 1, sensor_msgs::msg::PointField::FLOAT32,
      "origin_x", 1, sensor_msgs::msg::PointField::FLOAT32,
      "origin_y", 1, sensor_msgs::msg::PointField::FLOAT32,
      "origin_z", 1, sensor_msgs::msg::PointField::FLOAT32);
    modifier.resize(rays->points.size());
    sensor_msgs::PointCloud2Iterator<float> x(cloud, "x"), y(cloud, "y"), z(cloud, "z");
    sensor_msgs::PointCloud2Iterator<float> ox(cloud, "origin_x"), oy(cloud, "origin_y"), oz(cloud, "origin_z");
    size_t count = 0;
    for (const auto & point : rays->points) {
      const tf2::Vector3 endpoint(point.x, point.y, point.z);
      if (!std::isfinite(point.x) || !std::isfinite(point.y) || !std::isfinite(point.z) ||
        endpoint.length2() < 1.0 || point.offset_time > frame.span + 1.0)
      {
        continue;
      }
      const auto fixed = interpolate(frame.start, frame.end,
        frame.span > 0.0 ? point.offset_time / frame.span : 0.0);
      const auto end = frame.output.apply(fixed.apply(endpoint));
      const auto origin = frame.output.apply(fixed.apply(tf2::Vector3(0, 0, 0)));
      *x = end.x(); *y = end.y(); *z = end.z();
      *ox = origin.x(); *oy = origin.y(); *oz = origin.z();
      ++x; ++y; ++z; ++ox; ++oy; ++oz; ++count;
    }
    modifier.resize(count);
    no_return_publisher_->publish(cloud);
    RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 2000,
      "No-return clearing: %zu matched beams, original scan=%llu; exact per-beam origins",
      count, static_cast<unsigned long long>(timebase));
  }

  void on_cloud(const livox_ros_driver2::msg::CustomMsg::SharedPtr message)
  {
    if (message->points.empty()) {
      return;
    }
    const auto callback_started = std::chrono::steady_clock::now();
    double callback_period_ms = 0.0;
    if (has_last_cloud_callback_started_) {
      callback_period_ms = std::chrono::duration<double, std::milli>(
        callback_started - last_cloud_callback_started_).count();
    }
    last_cloud_callback_started_ = callback_started;
    has_last_cloud_callback_started_ = true;
    const auto now = get_clock()->now();
    const std::string source_frame = message->header.frame_id.empty() ? "mid360_link" : message->header.frame_id;
    uint32_t max_offset_ns = 0;
    for (const auto & point : message->points) {
      max_offset_ns = std::max(max_offset_ns, point.offset_time);
    }
    // Livox point offsets describe points after the scan start. When using
    // reception time, the callback runs after the complete packet has arrived;
    // using `now` as the scan start would therefore ask TF for a future
    // transform at `now + max_offset`. Anchor the scan at the estimated start.
    const auto scan_offset =
      rclcpp::Duration::from_nanoseconds(static_cast<int64_t>(max_offset_ns));
    const auto stamp = stamp_at_reception_ ?
      now - scan_offset :
      rclcpp::Time(message->header.stamp);
    const auto requested_end = stamp + scan_offset;

    // All points are deskewed into the output frame at the end of the scan.
    // Keep the header at that same reference time so consumers do not apply
    // another motion transform to a cloud that is already in base_link.
    //
    // Never block on TF. With reception stamps the scan end is "now", which no
    // odometry/IMU transform has reached yet, so every frame used to wait for
    // the next one (up to transform_timeout). Instead, times up to the newest
    // buffered transform are looked up exactly, and the short remaining gap is
    // extrapolated from the motion over the preceding velocity window. A gap
    // longer than transform_timeout still drops the frame, as before.
    const rclcpp::Time scan_start = stamp;
    const rclcpp::Time reference_stamp = requested_end;
    RigidTransform fixed_from_source_start;
    RigidTransform fixed_from_source_end;
    RigidTransform output_from_fixed;
    try {
      const auto no_wait = tf2::durationFromSec(0.0);
      const auto velocity_window = rclcpp::Duration::from_seconds(kExtrapolationVelocityWindowSec);
      const auto newest_transform = [&](const std::string & target, const std::string & source) {
          const auto latest = tf_buffer_.lookupTransform(target, source, tf2::TimePointZero, no_wait);
          return rclcpp::Time(latest.header.stamp, stamp.get_clock_type());
        };
      const auto transform_at = [&](
        const std::string & target, const std::string & source,
        const rclcpp::Time & newest, const rclcpp::Time & time) {
          // A zero stamp marks an all-static chain, valid at any time.
          if (newest.nanoseconds() == 0 || !(newest < time)) {
            return to_rigid(tf_buffer_.lookupTransform(target, source, time, no_wait));
          }
          if ((time - newest).nanoseconds() >
            rclcpp::Duration::from_seconds(transform_timeout_sec_).nanoseconds())
          {
            throw tf2::ExtrapolationException(
                    "newest transform is older than the scan by more than transform_timeout");
          }
          const rclcpp::Time anchor = newest - velocity_window;
          const RigidTransform before = to_rigid(
            tf_buffer_.lookupTransform(target, source, anchor, no_wait));
          const RigidTransform last = to_rigid(
            tf_buffer_.lookupTransform(target, source, newest, no_wait));
          return extrapolate(
            before, last,
            1.0 + static_cast<double>((time - newest).nanoseconds()) /
            static_cast<double>(velocity_window.nanoseconds()));
        };
      const rclcpp::Time newest_source = newest_transform(deskew_fixed_frame_, source_frame);
      fixed_from_source_start = transform_at(
        deskew_fixed_frame_, source_frame, newest_source, scan_start);
      fixed_from_source_end = transform_at(
        deskew_fixed_frame_, source_frame, newest_source, reference_stamp);
      if (output_frame_ == deskew_fixed_frame_) {
        output_from_fixed = {tf2::Quaternion::getIdentity(), tf2::Vector3(0.0, 0.0, 0.0)};
      } else {
        // Project the whole scan into the output frame at the scan end.  The
        // old code used the scan start, so points acquired at different
        // poses were published as one current base_link cloud.
        output_from_fixed = transform_at(
          output_frame_, deskew_fixed_frame_,
          newest_transform(output_frame_, deskew_fixed_frame_), reference_stamp);
      }
    } catch (const tf2::TransformException & error) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 2000,
        "Dropping Livox frame: no transform %s <- %s at scan stamp: %s",
        deskew_fixed_frame_.c_str(), source_frame.c_str(), error.what());
      return;
    }
    const double deskew_span_ns =
      static_cast<double>((reference_stamp - scan_start).nanoseconds());

    if (publish_no_return_) {
      projections_.insert_or_assign(message->timebase, FrameProjection{
        reference_stamp, source_frame, deskew_span_ns, fixed_from_source_start,
        fixed_from_source_end, output_from_fixed});
      flush_no_return(message->timebase);
      while (projections_.size() > 4) {projections_.erase(projections_.begin());}
    }

    std::vector<uint8_t> reflection_keep;
    std::size_t reflection_retained = message->points.size();
    int64_t reflection_filter_time_us = 0;
    reflection_noise_filter::Result reflection_result;
    if (reflection_noise_filter_enabled_) {
      const auto filter_start = std::chrono::steady_clock::now();
      std::vector<reflection_noise_filter::PointXYZ> source_points;
      source_points.reserve(message->points.size());
      for (const auto & input : message->points) {
        source_points.push_back({input.x, input.y, input.z});
      }
      reflection_result = reflection_noise_filter::filter_reflection_noise(
        source_points, filter_max_range_ > 0.0 ?
        std::min(reflection_noise_filter_max_range_, filter_max_range_) :
        reflection_noise_filter_max_range_);
      reflection_keep = std::move(reflection_result.keep_mask);
      reflection_retained = static_cast<std::size_t>(std::count(
          reflection_keep.begin(), reflection_keep.end(), static_cast<uint8_t>(1)));
      reflection_filter_time_us = std::chrono::duration_cast<std::chrono::microseconds>(
        std::chrono::steady_clock::now() - filter_start).count();
    }

    std::vector<OutputPoint> common_candidates;
    common_candidates.reserve(message->points.size());
    std::size_t tag_rejected = 0;
    for (std::size_t point_index = 0; point_index < message->points.size(); ++point_index) {
      if (reflection_noise_filter_enabled_ && !reflection_keep[point_index]) {
        continue;
      }
      const auto & input = message->points[point_index];
      if (!std::isfinite(input.x) || !std::isfinite(input.y) || !std::isfinite(input.z)) {
        continue;
      }
      const tf2::Vector3 source_point(input.x, input.y, input.z);
      const double source_range = source_point.length();
      const bool filtered_range = within_filter_range(source_range);
      if (tag_filter_enabled_ && filtered_range && !livox_tag_is_usable(input.tag)) {
        ++tag_rejected;
        continue;
      }
      const auto fixed_from_source = interpolate(
        fixed_from_source_start, fixed_from_source_end,
        deskew_span_ns > 0.0 ?
        static_cast<double>(input.offset_time) / deskew_span_ns : 0.0);
      const tf2::Vector3 output_point = output_from_fixed.apply(fixed_from_source.apply(source_point));
      const OutputPoint point{
        output_point, static_cast<float>(input.reflectivity),
        static_cast<float>(static_cast<double>(input.offset_time) * 1e-9),
        input.tag, input.line, source_range};

      if (!(filtered_range && in_mapping_wedge(output_point))) {
        common_candidates.push_back(point);
      }
    }

    std::vector<uint8_t> radius_keep(common_candidates.size(), 1);
    std::size_t radius_retained = common_candidates.size();
    double radius_filter_ms = 0.0;
    if (radius_filter_enabled_ && !common_candidates.empty()) {
      const auto radius_filter_started = std::chrono::steady_clock::now();
      pcl::PointCloud<pcl::PointXYZ>::Ptr cloud(new pcl::PointCloud<pcl::PointXYZ>);
      cloud->points.reserve(common_candidates.size());
      for (const auto & point : common_candidates) {
        cloud->points.emplace_back(
          static_cast<float>(point.position.x()),
          static_cast<float>(point.position.y()),
          static_cast<float>(point.position.z()));
      }
      cloud->width = static_cast<uint32_t>(cloud->points.size());
      cloud->height = 1;
      cloud->is_dense = true;
      if (radius_filter_range_ratio_ > 0.0 || radius_filter_near_range_ > 0.0) {
        std::vector<double> ranges;
        ranges.reserve(common_candidates.size());
        for (const auto & point : common_candidates) {
          ranges.push_back(point.source_range);
        }
        radius_keep = adaptive_radius_keep(
          cloud, ranges, radius_filter_radius_, radius_filter_range_ratio_,
          radius_filter_min_neighbors_, radius_filter_near_range_,
          radius_filter_near_min_neighbors_);
        radius_retained = static_cast<std::size_t>(
          std::count(radius_keep.begin(), radius_keep.end(), 1));
      } else {
        const auto kept_indices = rtabmap::util3d::radiusFiltering(
          cloud, static_cast<float>(radius_filter_radius_), radius_filter_min_neighbors_);
        std::fill(radius_keep.begin(), radius_keep.end(), 0);
        for (const int index : *kept_indices) {
          if (index >= 0 && static_cast<std::size_t>(index) < radius_keep.size()) {
            radius_keep[static_cast<std::size_t>(index)] = 1;
          }
        }
        radius_retained = kept_indices->size();
      }
      if (filter_max_range_ > 0.0) {
        for (std::size_t i = 0; i < common_candidates.size(); ++i) {
          if (!within_filter_range(common_candidates[i].source_range) && !radius_keep[i]) {
            radius_keep[i] = 1;
            ++radius_retained;
          }
        }
      }
      radius_filter_ms = std::chrono::duration<double, std::milli>(
        std::chrono::steady_clock::now() - radius_filter_started).count();
    }

    std::vector<OutputPoint> mapping_candidates;
    std::vector<OutputPoint> safety_points;
    if (publish_mapping_) {
      mapping_candidates.reserve(radius_retained);
    }
    if (publish_safety_) {
      safety_points.reserve(radius_retained);
    }
    for (std::size_t i = 0; i < common_candidates.size(); ++i) {
      if (!radius_keep[i]) {
        continue;
      }
      const auto & point = common_candidates[i];
      if (publish_safety_ && point.source_range >= safety_min_range_) {
        safety_points.push_back(point);
      }
      if (publish_mapping_ && point.source_range >= mapping_min_range_ &&
        point.position.z() >= mapping_min_height_ && point.position.z() <= mapping_max_height_ &&
        point.position.length() <= mapping_max_range_)
      {
        mapping_candidates.push_back(point);
      }
    }

    const auto mapping_points = publish_mapping_ ?
      retain_mapping_points(mapping_candidates) : std::vector<OutputPoint>{};
    std_msgs::msg::Header mapping_header = message->header;
    mapping_header.stamp = to_stamp(reference_stamp);
    mapping_header.frame_id = output_frame_;
    std_msgs::msg::Header safety_header = mapping_header;
    safety_header.stamp = to_stamp(reference_stamp);
    if (publish_mapping_) {
      auto cloud = make_cloud(mapping_header, mapping_points);
      mapping_publisher_->publish(cloud);
    }
    if (publish_safety_) {
      auto cloud = make_cloud(safety_header, safety_points);
      safety_publisher_->publish(cloud);
    }
    const double callback_process_ms = std::chrono::duration<double, std::milli>(
      std::chrono::steady_clock::now() - callback_started).count();
    RCLCPP_INFO_THROTTLE(
      get_logger(), *get_clock(), 2000,
      "Livox native filter period=%.1fms process=%.1fms radius=%.1fms tag=%s:%zu "
      "reflection=%s:%zu/%zu (%lld us; direction_review_count=%zu "
      "direction_kept_geometry=%zu direction_kept_unknown=%zu direction_rejected=%zu "
      "protect[anchored_plane=%zu reference_plane=%zu line=%zu small_face=%zu]), "
      "radius_points=%zu/%zu, mapping=%zu/%zu, safety=%zu/%zu",
      callback_period_ms, callback_process_ms, radius_filter_ms,
      tag_filter_enabled_ ? "on" : "off", tag_rejected,
      reflection_noise_filter_enabled_ ? "on" : "off",
      reflection_retained, message->points.size(),
      static_cast<long long>(reflection_filter_time_us),
      reflection_result.direction_review_count,
      reflection_result.direction_kept_geometry,
      reflection_result.direction_kept_unknown,
      reflection_result.direction_rejected,
      reflection_result.direction_kept_anchored_plane,
      reflection_result.direction_kept_reference_plane,
      reflection_result.direction_kept_line,
      reflection_result.direction_kept_small_face,
      radius_retained, common_candidates.size(), mapping_points.size(), message->points.size(),
      safety_points.size(), message->points.size());
  }

  bool publish_no_return_{false};
  std::string no_return_topic_;
  std::map<uint64_t, FrameProjection> projections_;
  std::map<uint64_t, livox_ros_driver2::msg::CustomMsg::SharedPtr> pending_rays_;
  rclcpp::Subscription<livox_ros_driver2::msg::CustomMsg>::SharedPtr no_return_subscription_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr no_return_publisher_;
  std::string input_topic_;
  std::string mapping_output_topic_;
  std::string safety_output_topic_;
  std::string output_frame_;
  std::string deskew_fixed_frame_;
  bool stamp_at_reception_{};
  bool publish_mapping_{};
  bool publish_safety_{};
  double transform_timeout_sec_{};
  int input_queue_size_{};
  std::chrono::steady_clock::time_point last_cloud_callback_started_{};
  bool has_last_cloud_callback_started_{false};
  double mapping_min_range_{};
  double mapping_min_height_{};
  double mapping_max_height_{};
  double mapping_max_range_{};
  double mapping_voxel_size_{};
  int mapping_min_neighbor_voxels_{};
  bool mapping_wedge_enabled_{};
  double mapping_wedge_front_x_{};
  double mapping_wedge_center_y_{};
  double mapping_wedge_front_y_min_{};
  double mapping_wedge_front_y_max_{};
  double mapping_wedge_min_z_{};
  double mapping_wedge_max_z_{};
  double mapping_wedge_opening_deg_{};
  double mapping_wedge_top_opening_deg_{};
  bool radius_filter_enabled_{};
  double radius_filter_radius_{};
  int radius_filter_min_neighbors_{};
  double radius_filter_range_ratio_{};
  double radius_filter_near_range_{};
  int radius_filter_near_min_neighbors_{};
  double filter_max_range_{};
  double reflection_noise_filter_max_range_{2.0};
  bool tag_filter_enabled_{};
  bool reflection_noise_filter_enabled_{};
  double safety_min_range_{};
  tf2_ros::Buffer tf_buffer_;
  tf2_ros::TransformListener tf_listener_;
  rclcpp::Subscription<livox_ros_driver2::msg::CustomMsg>::SharedPtr subscription_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr mapping_publisher_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr safety_publisher_;
};

}  // namespace openflex_livox_preprocessor

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<openflex_livox_preprocessor::LivoxPreprocessor>());
  rclcpp::shutdown();
  return 0;
}
