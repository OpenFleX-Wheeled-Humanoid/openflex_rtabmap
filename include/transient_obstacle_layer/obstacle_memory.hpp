// Copyright 2026 OpenFlex contributors
// Licensed under the Apache License, Version 2.0.
//
// Remembers obstacles in every direction around the robot, with three rules only:
//  1. A cell the obstacle cloud reports is remembered at once.
//  2. It is forgotten 30 s (`duration`) after it was last reported.
//  3. It is forgotten earlier only when the LiDAR sees that exact spot empty: a beam
//     of the full cloud passes through the cell, at the height the obstacle was seen
//     at, and comes back from beyond it.
// Not seeing it is not evidence: the spot may be hidden behind something nearer
// (2026-11-11: an obstacle 5 m away was dropped while a nearer one blocked the
// view), out of the beams, or simply missing from one scan. The full cloud is used
// because the obstacle cloud drops returns on the saved map, so walls behind a
// spot would otherwise never count. Beams grazing the floor are not used.

#ifndef TRANSIENT_OBSTACLE_LAYER__OBSTACLE_MEMORY_HPP_
#define TRANSIENT_OBSTACLE_LAYER__OBSTACLE_MEMORY_HPP_

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <iterator>
#include <string>
#include <unordered_map>
#include <vector>

namespace transient_obstacle_layer
{

struct MemoryCell
{
  double x;
  double y;
};

struct MemoryPoint
{
  double x;
  double y;
  double z;
};

struct MemoryRay
{
  MemoryPoint origin;
  MemoryPoint end;
};

struct MemoryParams
{
  double duration{30.0};          // s since last reported; 0 disables the memory
  double max_range{8.0};          // m from the sensor; farther returns are not remembered
  double sensor_offset{0.30};     // m ahead of the robot origin (MID-360 in base_link)
  double sensor_height{0.12};     // m above the robot origin
  double clear_margin{0.10};      // m a ray must continue past a cell to clear it
  double height_tolerance{0.05};  // m below the lowest seen point a ray still clears
  // m above the highest seen point a ray still clears. Sparse returns leave a noise
  // cell or a passer-by with a one-height band that no beam ever matches exactly.
  double height_tolerance_above{0.0};
  double clear_min_height{-0.05};  // m above the robot origin; lower rays graze the floor
  double resolution{0.05};        // m
};

struct RobotPose
{
  double x;
  double y;
  double yaw;
  double z{0.0};
};

inline MemoryCell transformMemoryCell(const MemoryCell & cell, const RobotPose & transform)
{
  const double cosine = std::cos(transform.yaw);
  const double sine = std::sin(transform.yaw);
  return {
    transform.x + cosine * cell.x - sine * cell.y,
    transform.y + sine * cell.x + cosine * cell.y};
}

inline MemoryPoint sensorOrigin(const RobotPose & robot, const MemoryParams & params)
{
  return {
    robot.x + params.sensor_offset * std::cos(robot.yaw),
    robot.y + params.sensor_offset * std::sin(robot.yaw),
    robot.z + params.sensor_height};
}

class LocalizationMemoryGate
{
public:
  // Memory starts only after RTAB-Map verifies a map match. Once started, it
  // remains enabled through brief localization gaps until the layer restarts.
  bool observe(const std::string & state)
  {
    if (state == "global" || state == "tracking") {
      enabled_ = true;
    }
    return enabled_;
  }

  bool enabled() const {return enabled_;}

private:
  bool enabled_{false};
};

class ObstacleMemory
{
public:
  void configure(const MemoryParams & params) {params_ = params;}

  void clear() {remembered_.clear();}

  size_t size() const {return remembered_.size();}

  // Call once for each accepted obstacle cloud, with its points in the memory frame.
  void observe(const std::vector<MemoryPoint> & points, const RobotPose & robot, double now)
  {
    if (params_.duration <= 0.0) {
      return;
    }
    ++generation_;
    const MemoryPoint sensor = sensorOrigin(robot, params_);
    const double expires = now + params_.duration;
    for (const auto & point : points) {
      if (std::hypot(point.x - sensor.x, point.y - sensor.y) > params_.max_range) {
        continue;
      }
      auto inserted = remembered_.try_emplace(
        key(point.x, point.y),
        Entry{{point.x, point.y}, point.z, point.z, expires, generation_});
      if (!inserted.second) {
        auto & entry = inserted.first->second;
        entry.min_z = std::min(entry.min_z, point.z);
        entry.max_z = std::max(entry.max_z, point.z);
        entry.expires = expires;
        entry.generation = generation_;
      }
    }
    expire(now);
  }

  // Forget remembered cells that a ray of `rays` (memory frame) sees through.
  // Cells reported by the latest obstacle cloud are kept.
  void clearSeenThrough(const std::vector<MemoryPoint> & rays, const RobotPose & robot)
  {
    if (remembered_.empty() || rays.empty()) {
      return;
    }
    const auto sensor = sensorOrigin(robot, params_);
    std::vector<MemoryRay> explicit_rays;
    explicit_rays.reserve(rays.size());
    for (const auto & end : rays) {explicit_rays.push_back({sensor, end});}
    clearExplicitRays(explicit_rays, robot.z + params_.clear_min_height);
  }

  // No-return endpoints are accepted only on the separate explicit-ray input.
  // Exact deskewed origins prevent robot motion from shifting a clearing beam.
  void clearExplicitRays(const std::vector<MemoryRay> & rays, double min_height)
  {
    if (!remembered_.empty() && !rays.empty()) {
      clearRayCells(rays, rays.front().origin, min_height);
    }
  }

  void expire(double now)
  {
    for (auto it = remembered_.begin(); it != remembered_.end(); ) {
      it = it->second.expires <= now ? remembered_.erase(it) : std::next(it);
    }
  }

  std::vector<MemoryCell> remembered() const
  {
    std::vector<MemoryCell> cells;
    cells.reserve(remembered_.size());
    for (const auto & entry : remembered_) {
      cells.push_back(entry.second.cell);
    }
    return cells;
  }

private:
  struct Entry
  {
    MemoryCell cell;
    double min_z;
    double max_z;
    double expires;
    uint64_t generation;  // obstacle cloud that last reported the cell
  };

  struct Ray
  {
    double dx;      // unit direction
    double dy;
    double length;  // m in the plane
    double dz;      // height change per metre in the plane
    MemoryPoint origin;
  };

  // Rays are binned by bearing so each remembered cell checks only the rays
  // that can pass within one cell of it.
  void clearRayCells(
    const std::vector<MemoryRay> & points, const MemoryPoint & sensor, double min_height)
  {
    constexpr double kPi = 3.14159265358979323846;
    constexpr int kBins = 720;
    constexpr double kBinWidth = 2.0 * kPi / kBins;
    std::vector<std::vector<Ray>> bins(kBins);
    double origin_radius = 0.0;
    for (const auto & point : points) {
      const double dx = point.end.x - point.origin.x;
      const double dy = point.end.y - point.origin.y;
      origin_radius = std::max(origin_radius,
        std::hypot(point.origin.x - sensor.x, point.origin.y - sensor.y));
      const double length = std::hypot(dx, dy);
      if (length <= params_.clear_margin) {
        continue;
      }
      bins[bin(std::atan2(dy, dx), kBinWidth, kBins)].push_back(
        {dx / length, dy / length, length, (point.end.z - point.origin.z) / length, point.origin});
    }
    const double radius = params_.resolution;
    for (auto it = remembered_.begin(); it != remembered_.end(); ) {
      const auto & entry = it->second;
      const double cx = entry.cell.x - sensor.x;
      const double cy = entry.cell.y - sensor.y;
      const double range = std::hypot(cx, cy);
      bool seen_through = false;
      if (range > radius && entry.generation != generation_) {
        const int center = bin(std::atan2(cy, cx), kBinWidth, kBins);
        const int span = range <= radius + origin_radius ? kBins / 2 :
          1 + static_cast<int>(std::asin((radius + origin_radius) / range) / kBinWidth);
        for (int offset = -span; offset <= span && !seen_through; ++offset) {
          for (const auto & ray : bins[(center + offset + kBins) % kBins]) {
            const double rx = entry.cell.x - ray.origin.x;
            const double ry = entry.cell.y - ray.origin.y;
            const double along = rx * ray.dx + ry * ray.dy;
            if (along <= 0.0 || ray.length < along + params_.clear_margin ||
              std::abs(rx * ray.dy - ry * ray.dx) > radius)
            {
              continue;
            }
            const double z = ray.origin.z + ray.dz * along;
            if (z >= min_height && z >= entry.min_z - params_.height_tolerance &&
              z <= entry.max_z + params_.height_tolerance_above)
            {
              seen_through = true;
              break;
            }
          }
        }
      }
      it = seen_through ? remembered_.erase(it) : std::next(it);
    }
  }

  static int bin(double angle, double width, int bins)
  {
    const int index = static_cast<int>(std::floor((angle + 3.14159265358979323846) / width));
    return std::clamp(index, 0, bins - 1);
  }

  int64_t key(double x, double y) const
  {
    const int64_t ix = static_cast<int64_t>(std::floor(x / params_.resolution));
    const int64_t iy = static_cast<int64_t>(std::floor(y / params_.resolution));
    return (ix << 32) ^ (iy & 0xffffffffLL);
  }

  MemoryParams params_;
  uint64_t generation_{0};
  std::unordered_map<int64_t, Entry> remembered_;
};

}  // namespace transient_obstacle_layer

#endif  // TRANSIENT_OBSTACLE_LAYER__OBSTACLE_MEMORY_HPP_
