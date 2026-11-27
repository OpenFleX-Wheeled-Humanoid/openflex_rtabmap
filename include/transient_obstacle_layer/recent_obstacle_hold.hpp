// Copyright 2026 OpenFlex contributors
// Licensed under the Apache License, Version 2.0.
//
// Keeps an obstacle cell drawn for a short time after the cloud stops reporting
// it. Sparse or distant obstacles get only a few LiDAR returns, and upstream
// filtering keeps a different subset each scan, so a cell that is really there
// can be missing from a single cloud. Without a hold it blinks in the costmap.
// A cell is cleared only once it has been absent for the whole hold duration.

#ifndef TRANSIENT_OBSTACLE_LAYER__RECENT_OBSTACLE_HOLD_HPP_
#define TRANSIENT_OBSTACLE_LAYER__RECENT_OBSTACLE_HOLD_HPP_

#include <cmath>
#include <cstdint>
#include <iterator>
#include <unordered_map>
#include <vector>

#include "transient_obstacle_layer/obstacle_memory.hpp"

namespace transient_obstacle_layer
{

class RecentObstacleHold
{
public:
  void configure(double duration, double resolution)
  {
    duration_ = duration;
    resolution_ = resolution;
  }

  void clear()
  {
    seen_.clear();
    last_update_ = -1.0;
  }

  // Call once for each accepted cloud, with the cells it reports.
  void observe(const std::vector<MemoryCell> & current, double now)
  {
    last_update_ = now;
    if (duration_ <= 0.0 || resolution_ <= 0.0) {
      seen_.clear();
      return;
    }
    for (const auto & cell : current) {
      seen_[key(cell)] = {cell, now};
    }
    expire(now);
  }

  // Cells reported within the hold duration but missing from the latest cloud.
  std::vector<MemoryCell> held(double now)
  {
    expire(now);
    std::vector<MemoryCell> cells;
    for (const auto & entry : seen_) {
      if (entry.second.seen < last_update_) {
        cells.push_back(entry.second.cell);
      }
    }
    return cells;
  }

private:
  struct Entry
  {
    MemoryCell cell;
    double seen;
  };

  void expire(double now)
  {
    for (auto it = seen_.begin(); it != seen_.end(); ) {
      it = now - it->second.seen > duration_ ? seen_.erase(it) : std::next(it);
    }
  }

  int64_t key(const MemoryCell & cell) const
  {
    const int64_t ix = static_cast<int64_t>(std::floor(cell.x / resolution_));
    const int64_t iy = static_cast<int64_t>(std::floor(cell.y / resolution_));
    return (ix << 32) ^ (iy & 0xffffffffLL);
  }

  double duration_{0.0};
  double resolution_{0.05};
  double last_update_{-1.0};
  std::unordered_map<int64_t, Entry> seen_;
};

}  // namespace transient_obstacle_layer

#endif  // TRANSIENT_OBSTACLE_LAYER__RECENT_OBSTACLE_HOLD_HPP_
