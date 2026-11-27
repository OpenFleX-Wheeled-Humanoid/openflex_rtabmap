// Copyright 2026 OpenFlex contributors
// Licensed under the Apache License, Version 2.0.

#include "openflex_se2_planner/se2_search.hpp"

#include <algorithm>
#include <deque>
#include <chrono>
#include <cmath>
#include <limits>
#include <queue>
#include <utility>

#include "nav2_util/line_iterator.hpp"

namespace openflex_se2_planner
{
namespace
{

using openflex_nav_core::TrajectoryCost;
using openflex_nav_core::footprintClearanceCost;
using openflex_nav_core::kPi;
using openflex_nav_core::motionAngle;
using openflex_nav_core::moveCost;
using openflex_nav_core::wrapAngle;

constexpr uint8_t kLethal = 254;
constexpr uint8_t kUnknown = 255;
constexpr float kInfinity = std::numeric_limits<float>::infinity();
using Clock = std::chrono::steady_clock;

// Exact Euclidean distance transform (Felzenszwalb) of the cells a footprint may not touch.
void distanceTransform1d(
  const std::vector<float> & f, std::vector<float> & d, std::vector<int> & v, std::vector<float> & z)
{
  const int n = static_cast<int>(f.size());
  int k = 0;
  v[0] = 0;
  z[0] = -kInfinity;
  z[1] = kInfinity;
  for (int q = 1; q < n; ++q) {
    float s;
    while (true) {
      const int p = v[k];
      s = ((f[q] + q * q) - (f[p] + p * p)) / (2.0f * (q - p));
      if (s > z[k] || k == 0) {
        break;
      }
      --k;
    }
    ++k;
    v[k] = q;
    z[k] = s;
    z[k + 1] = kInfinity;
  }
  k = 0;
  for (int q = 0; q < n; ++q) {
    while (z[k + 1] < q) {
      ++k;
    }
    const int p = v[k];
    d[q] = static_cast<float>((q - p) * (q - p)) + f[p];
  }
}

std::vector<float> obstacleDistance(const GridView & grid, bool allow_unknown)
{
  constexpr float kFar = 1e9f;
  const int w = grid.width;
  const int h = grid.height;
  std::vector<float> squared(static_cast<size_t>(w) * h, kFar);
  for (int y = 0; y < h; ++y) {
    for (int x = 0; x < w; ++x) {
      const uint8_t cost = grid.at(x, y);
      if (cost == kLethal || (cost == kUnknown && !allow_unknown)) {
        squared[static_cast<size_t>(y) * w + x] = 0.0f;
      }
    }
  }
  const int longest = std::max(w, h);
  std::vector<int> v(longest);
  std::vector<float> z(longest + 1);
  std::vector<float> in(h), out(h);
  for (int x = 0; x < w; ++x) {
    for (int y = 0; y < h; ++y) {in[y] = squared[static_cast<size_t>(y) * w + x];}
    distanceTransform1d(in, out, v, z);
    for (int y = 0; y < h; ++y) {squared[static_cast<size_t>(y) * w + x] = out[y];}
  }
  in.resize(w);
  out.resize(w);
  for (int y = 0; y < h; ++y) {
    std::copy_n(squared.begin() + static_cast<size_t>(y) * w, w, in.begin());
    distanceTransform1d(in, out, v, z);
    std::copy_n(out.begin(), w, squared.begin() + static_cast<size_t>(y) * w);
  }
  for (auto & value : squared) {
    value = std::sqrt(value) * static_cast<float>(grid.resolution);
  }
  return squared;
}

struct Sweep
{
  bool free{false};
  double clearance{0.0};
  double band{0.0};  // m of the move with the centre in the inflation band
};

class Planner
{
public:
  Planner(
    const Se2Search & owner, const GridView & grid, const std::vector<FootprintSample> & samples,
    double inscribed, double circumscribed, const Pose2 & start, const SearchParams & params)
  : owner_(owner), grid_(grid), samples_(samples), inscribed_(inscribed),
    circumscribed_(circumscribed), start_(start), params_(params),
    began_(Clock::now())
  {
    distance_ = obstacleDistance(grid_, params_.allow_unknown);
    collision_index_.rebuild(grid_.cells, grid_.width, grid_.height);
    overlap_ = owner_.outlineHitsLethal(grid_, start_, params_.allow_unknown, &collision_index_);
  }

  bool startOverlaps() const {return overlap_;}

  // The goal pose is occupied: the free pose nearest to it that the start can reach.
  // Poses up to kSlack farther than the nearest also qualify, and the one quickest to
  // reach wins (path from the start plus the turn from the goal heading), so a box on
  // the goal is approached from the robot's side rather than driven around.
  bool nearestFreeGoal(const Pose2 & goal, Pose2 & out) const
  {
    constexpr double kSlack = 0.10;
    const int w = grid_.width;
    const int h = grid_.height;
    const double res = grid_.resolution;
    int sx, sy;
    if (!grid_.toCell(start_.x, start_.y, sx, sy)) {
      return false;
    }
    // Breadth-first path length from the start through cells the heuristic passes.
    const double blocked_below = inscribed_ - 2.0 * res;
    std::vector<float> from_start(static_cast<size_t>(w) * h, kInfinity);
    std::deque<int> queue{sy * w + sx};
    from_start[queue.front()] = 0.0f;
    while (!queue.empty()) {
      const int index = queue.front();
      queue.pop_front();
      const int x = index % w;
      const int y = index / w;
      for (int dy = -1; dy <= 1; ++dy) {
        for (int dx = -1; dx <= 1; ++dx) {
          const int nx = x + dx;
          const int ny = y + dy;
          if ((dx == 0 && dy == 0) || nx < 0 || ny < 0 || nx >= w || ny >= h) {
            continue;
          }
          const int next = ny * w + nx;
          if (from_start[next] != kInfinity) {
            continue;
          }
          const bool near_start = overlap_ && std::hypot(
            (nx - sx) * res, (ny - sy) * res) <= params_.escape_distance;
          if (distance_[next] < blocked_below && !near_start) {
            continue;
          }
          from_start[next] = from_start[index] + static_cast<float>(
            (dx != 0 && dy != 0 ? 1.41421356 : 1.0) * res);
          queue.push_back(next);
        }
      }
    }
    const int reach = static_cast<int>(std::ceil(params_.occupied_goal_search_radius / res));
    std::vector<std::pair<double, std::pair<int, int>>> offsets;
    for (int dy = -reach; dy <= reach; ++dy) {
      for (int dx = -reach; dx <= reach; ++dx) {
        const double d = std::hypot(dx, dy) * res;
        if (d <= params_.occupied_goal_search_radius) {
          offsets.push_back({d, {dx, dy}});
        }
      }
    }
    std::sort(offsets.begin(), offsets.end());
    const int bins = std::max(1, params_.heading_bins);
    double nearest = kInfinity;
    double best_time = kInfinity;
    for (const auto & entry : offsets) {
      if (entry.first > nearest + kSlack) {
        break;
      }
      const Pose2 base{
        goal.x + entry.second.first * res, goal.y + entry.second.second * res, goal.yaw};
      int cx, cy;
      if (!grid_.toCell(base.x, base.y, cx, cy)) {
        continue;
      }
      const float path = from_start[static_cast<size_t>(cy) * w + cx];
      if (path == kInfinity) {
        continue;
      }
      // The heading closest to the goal heading that fits here; between the two sides
      // of an equal turn, the one facing the way the robot arrives from the start.
      const double approach = std::atan2(base.y - start_.y, base.x - start_.x);
      for (int k = 0; k <= bins / 2; ++k) {
        bool found = false;
        Pose2 chosen = base;
        for (const int sign : {1, -1}) {
          if (sign < 0 && (k == 0 || 2 * k == bins)) {
            continue;
          }
          Pose2 candidate = base;
          candidate.yaw = wrapAngle(goal.yaw + sign * k * 2.0 * kPi / bins);
          if (!poseFree(candidate)) {
            continue;
          }
          if (!found || std::abs(wrapAngle(candidate.yaw - approach)) <
            std::abs(wrapAngle(chosen.yaw - approach)))
          {
            chosen = candidate;
          }
          found = true;
        }
        if (!found) {
          continue;
        }
        nearest = std::min(nearest, entry.first);
        const double time = path / params_.motion.cruise_speed +
          std::abs(wrapAngle(chosen.yaw - goal.yaw)) / params_.motion.yaw_rate;
        if (time < best_time) {
          best_time = time;
          out = chosen;
        }
        break;
      }
    }
    return best_time != kInfinity;
  }

  bool outOfTime() const
  {
    return std::chrono::duration<double>(Clock::now() - began_).count() > params_.max_planning_time;
  }

  bool nearStart(const Pose2 & pose) const
  {
    return std::hypot(pose.x - start_.x, pose.y - start_.y) <= params_.escape_distance;
  }

  bool poseFree(const Pose2 & pose) const
  {
    return !owner_.outlineHitsLethal(grid_, pose, params_.allow_unknown, &collision_index_);
  }

  double clearance(const Pose2 & pose) const
  {
    return footprintClearanceCost(
      samples_, pose, [this](double x, double y) -> double {
        int mx, my;
        if (!grid_.toCell(x, y, mx, my)) {
          return 252.0;
        }
        return openflex_nav_core::cellClearanceCost(grid_.at(mx, my));
      });
  }

  // 1 when the robot centre is on an inflated cell, the band drawn around obstacles.
  double inBand(const Pose2 & pose) const
  {
    int mx, my;
    if (!grid_.toCell(pose.x, pose.y, mx, my)) {
      return 0.0;
    }
    const unsigned char cell = grid_.at(mx, my);
    return cell > 0 && cell < 254 ? 1.0 : 0.0;
  }

  // Seconds charged for driving a to b with the centre in the band.
  double bandCost(const Pose2 & a, const Pose2 & b) const
  {
    return params_.band_penalty * std::hypot(b.x - a.x, b.y - a.y) * 0.5 * (inBand(a) + inBand(b));
  }

  // Walks a straight move at map resolution, heading interpolated along it.
  Sweep sweep(const Pose2 & a, const Pose2 & b) const
  {
    Sweep result;
    const double distance = std::hypot(b.x - a.x, b.y - a.y);
    const double dyaw = wrapAngle(b.yaw - a.yaw);
    const int steps = std::max(
      1, static_cast<int>(std::ceil(std::max(distance / grid_.resolution, std::abs(dyaw) / 0.05))));
    double sum = 0.0;
    double band = 0.0;
    for (int i = 0; i <= steps; ++i) {
      const double t = static_cast<double>(i) / steps;
      const Pose2 pose{a.x + t * (b.x - a.x), a.y + t * (b.y - a.y), a.yaw + t * dyaw};
      if (!poseFree(pose)) {
        return result;
      }
      sum += clearance(pose);
      band += inBand(pose);
    }
    result.free = true;
    result.clearance = sum / (steps + 1);
    result.band = distance * band / (steps + 1);
    return result;
  }

  // Cost-to-goal on the grid for a chassis that fits in some heading. Blocks only what is
  // blocked in every heading, and charges centre-cell clearance, which never exceeds the
  // outline clearance the real edges pay.
  void buildHeuristic(const Pose2 & goal)
  {
    const int w = grid_.width;
    const int h = grid_.height;
    heuristic_.assign(static_cast<size_t>(w) * h, kInfinity);
    int gx, gy;
    if (!grid_.toCell(goal.x, goal.y, gx, gy)) {
      return;
    }
    using Item = std::pair<float, int>;
    std::priority_queue<Item, std::vector<Item>, std::greater<Item>> open;
    heuristic_[static_cast<size_t>(gy) * w + gx] = 0.0f;
    open.push({0.0f, gy * w + gx});
    const double blocked_below = inscribed_ - 2.0 * grid_.resolution;
    const double per_metre = 1.0 / params_.motion.cruise_speed;
    static constexpr int kDx[8] = {1, 1, 0, -1, -1, -1, 0, 1};
    static constexpr int kDy[8] = {0, 1, 1, 1, 0, -1, -1, -1};
    while (!open.empty()) {
      const auto [cost, index] = open.top();
      open.pop();
      if (cost > heuristic_[index]) {
        continue;
      }
      const int x = index % w;
      const int y = index / w;
      for (int i = 0; i < 8; ++i) {
        const int nx = x + kDx[i];
        const int ny = y + kDy[i];
        if (nx < 0 || ny < 0 || nx >= w || ny >= h) {
          continue;
        }
        const int next = ny * w + nx;
        if (distance_[next] < blocked_below) {
          const double wx = grid_.origin_x + (nx + 0.5) * grid_.resolution;
          const double wy = grid_.origin_y + (ny + 0.5) * grid_.resolution;
          if (!(overlap_ && std::hypot(wx - start_.x, wy - start_.y) <= params_.escape_distance)) {
            continue;
          }
        }
        const uint8_t raw = grid_.at(nx, ny);
        const double clearance_cost = raw == kUnknown ? 0.0 : static_cast<double>(raw);
        const double length = (i % 2 ? 1.41421356 : 1.0) * grid_.resolution;
        const float candidate = cost + static_cast<float>(
          length * per_metre *
          (1.0 + openflex_nav_core::clearancePenalty(clearance_cost, params_.motion)));
        if (candidate < heuristic_[next]) {
          heuristic_[next] = candidate;
          open.push({candidate, next});
        }
      }
    }
  }

  float heuristicAt(double x, double y) const
  {
    int mx, my;
    if (!grid_.toCell(x, y, mx, my)) {
      return kInfinity;
    }
    return heuristic_[static_cast<size_t>(my) * grid_.width + mx];
  }

  // Lattice A*, anchored on the start pose so the start is an exact state.
  std::vector<Pose2> search(const Pose2 & goal, double step, int & expansions)
  {
    const int bins = params_.heading_bins;
    const double res = grid_.resolution;
    const int offset_x = static_cast<int>(std::floor((start_.x - grid_.origin_x) / step));
    const int offset_y = static_cast<int>(std::floor((start_.y - grid_.origin_y) / step));
    const int width = offset_x + static_cast<int>(
      std::ceil((grid_.origin_x + grid_.width * res - start_.x) / step)) + 1;
    const int height = offset_y + static_cast<int>(
      std::ceil((grid_.origin_y + grid_.height * res - start_.y) / step)) + 1;
    const size_t total = static_cast<size_t>(width) * height * bins;
    std::vector<float> g(total, kInfinity);
    std::vector<int> parent(total, -1);
    std::vector<float> direction(total, std::numeric_limits<float>::quiet_NaN());
    std::vector<float> node_clearance(total, -1.0f);
    std::vector<uint8_t> closed(total, 0);
    const double bin_size = 2.0 * kPi / bins;

    const auto indexOf = [&](int ix, int iy, int k) {
        return static_cast<int>((static_cast<size_t>(iy) * width + ix) * bins + k);
      };
    const auto poseOf = [&](int index) {
        const int k = index % bins;
        const int cell = index / bins;
        return Pose2{
          start_.x + (cell % width - offset_x) * step,
          start_.y + (cell / width - offset_y) * step,
          wrapAngle(start_.yaw + k * bin_size)};
      };
    const auto clearanceOf = [&](int index, const Pose2 & pose) {
        if (node_clearance[index] >= 0.0f) {
          return static_cast<double>(node_clearance[index]);
        }
        const double value = clearance(pose);
        node_clearance[index] = static_cast<float>(value);
        return value;
      };
    const auto estimate = [&](const Pose2 & pose) -> float {
        const float position = heuristicAt(pose.x, pose.y);
        if (position == kInfinity) {
          return kInfinity;
        }
        return std::max(
          static_cast<float>(params_.heuristic_weight) * position,
          static_cast<float>(std::abs(wrapAngle(goal.yaw - pose.yaw)) / params_.motion.yaw_rate));
      };

    using Item = std::pair<float, int>;
    std::priority_queue<Item, std::vector<Item>, std::greater<Item>> open;
    const int origin = indexOf(offset_x, offset_y, 0);
    g[origin] = 0.0f;
    open.push({estimate(start_), origin});

    float best_goal = kInfinity;
    int best_goal_parent = -1;
    const double goal_radius = 1.5 * step + params_.goal_tolerance;
    static constexpr int kMoves[16][2] = {
      {1, 0}, {1, 1}, {0, 1}, {-1, 1}, {-1, 0}, {-1, -1}, {0, -1}, {1, -1},
      {2, 1}, {1, 2}, {-1, 2}, {-2, 1}, {-2, -1}, {-1, -2}, {1, -2}, {2, -1}};

    const auto relax = [&](int from, const Pose2 & a, int to) {
        if (closed[to]) {
          return;
        }
        const Pose2 b = poseOf(to);
        TrajectoryCost edge(params_.motion);
        if (std::isnan(direction[from])) {
          edge.start(a);
        } else {
          edge.startMoving(a, direction[from]);
        }
        const double clear = 0.5 * (clearanceOf(from, a) + clearanceOf(to, b));
        edge.add(b, clear);
        const float candidate = g[from] + static_cast<float>(edge.cost().total() + bandCost(a, b));
        if (candidate >= g[to]) {
          return;
        }
        const float h = estimate(b);
        if (h == kInfinity || !poseFree(b)) {
          return;
        }
        // One intermediate pose is enough at this pitch; the final path is re-verified.
        const Pose2 middle{
          0.5 * (a.x + b.x), 0.5 * (a.y + b.y), a.yaw + 0.5 * wrapAngle(b.yaw - a.yaw)};
        if (!poseFree(middle)) {
          return;
        }
        g[to] = candidate;
        parent[to] = from;
        const double dx = b.x - a.x;
        const double dy = b.y - a.y;
        direction[to] = std::hypot(dx, dy) > 1e-6 ?
          static_cast<float>(std::atan2(dy, dx)) : direction[from];
        open.push({candidate + h, to});
      };

    while (!open.empty()) {
      const auto [f, index] = open.top();
      open.pop();
      if (closed[index]) {
        continue;
      }
      if (f >= best_goal) {
        break;
      }
      closed[index] = 1;
      if ((++expansions & 255) == 0 && outOfTime()) {
        break;
      }
      const Pose2 a = poseOf(index);
      if (std::hypot(goal.x - a.x, goal.y - a.y) <= goal_radius) {
        const Sweep last = sweep(a, goal);
        if (last.free) {
          TrajectoryCost edge(params_.motion);
          if (std::isnan(direction[index])) {
            edge.start(a);
          } else {
            edge.startMoving(a, direction[index]);
          }
          edge.add(goal, last.clearance);
          const float candidate = g[index] + static_cast<float>(
            edge.cost().total() + params_.band_penalty * last.band);
          if (candidate < best_goal) {
            best_goal = candidate;
            best_goal_parent = index;
          }
        }
      }
      const int k = index % bins;
      const int cell = index / bins;
      const int ix = cell % width;
      const int iy = cell / width;
      for (int m = 0; m < 16; ++m) {
        const int nx = ix + kMoves[m][0];
        const int ny = iy + kMoves[m][1];
        if (nx < 0 || ny < 0 || nx >= width || ny >= height) {
          continue;
        }
        relax(index, a, indexOf(nx, ny, k));
        if (m < 8) {
          // Turning while moving: nearly free in time, unlike stopping to turn.
          relax(index, a, indexOf(nx, ny, (k + 1) % bins));
          relax(index, a, indexOf(nx, ny, (k + bins - 1) % bins));
        }
      }
      relax(index, a, indexOf(ix, iy, (k + 1) % bins));
      relax(index, a, indexOf(ix, iy, (k + bins - 1) % bins));
    }

    std::vector<Pose2> vertices;
    if (best_goal_parent < 0) {
      return vertices;
    }
    vertices.push_back(goal);
    for (int index = best_goal_parent; index >= 0; index = parent[index]) {
      vertices.push_back(poseOf(index));
    }
    std::reverse(vertices.begin(), vertices.end());
    return vertices;
  }

  double chainCost(
    const std::vector<Pose2> & v, const std::vector<double> & clear,
    const std::vector<double> & band, size_t first, size_t last,
    bool has_direction, double incoming) const
  {
    TrajectoryCost chain(params_.motion);
    if (has_direction) {
      chain.startMoving(v[first], incoming);
    } else {
      chain.start(v[first]);
    }
    double banded = 0.0;
    for (size_t i = first; i < last; ++i) {
      chain.add(v[i + 1], clear[i]);
      banded += band[i];
    }
    return chain.cost().total() + params_.band_penalty * banded;
  }

  // Whether every vertex strictly between first and last lies within
  // max_shortcut_deviation of the straight move first -> last.
  bool closeToShortcut(const std::vector<Pose2> & v, size_t first, size_t last) const
  {
    const double dx = v[last].x - v[first].x;
    const double dy = v[last].y - v[first].y;
    const double length = std::hypot(dx, dy);
    for (size_t k = first + 1; k < last; ++k) {
      const double rx = v[k].x - v[first].x;
      const double ry = v[k].y - v[first].y;
      const double along = length > 1e-9 ? (rx * dx + ry * dy) / length : 0.0;
      const double off = along <= 0.0 || length <= 1e-9 ? std::hypot(rx, ry) :
        along >= length ? std::hypot(v[k].x - v[last].x, v[k].y - v[last].y) :
        std::abs(rx * dy - ry * dx) / length;
      if (off > params_.max_shortcut_deviation) {
        return false;
      }
    }
    return true;
  }

  // Replaces runs of vertices with one straight move whenever the shared cost says it is
  // cheaper. Near inflation the move must also stay close to the vertices it replaces.
  // Rolling turns come out of this: a rotation plus a move merge into one.
  void shortcut(std::vector<Pose2> & v) const
  {
    constexpr size_t kWindow = 60;
    for (int pass = 0; pass < 2; ++pass) {
      std::vector<double> clear(v.size(), 0.0);
      std::vector<double> band(v.size(), 0.0);
      for (size_t i = 0; i + 1 < v.size(); ++i) {
        const Sweep line = sweep(v[i], v[i + 1]);
        clear[i] = line.clearance;
        band[i] = line.band;
      }
      bool has_direction = false;
      double incoming = 0.0;
      for (size_t i = 0; i + 2 < v.size(); ++i) {
        const size_t far = std::min(v.size() - 1, i + kWindow);
        for (size_t j = far; j >= i + 2; --j) {
          const bool far = !closeToShortcut(v, i, j);
          // Look one move past j, so the turn into the next segment is charged to both sides.
          const size_t tail = std::min(v.size() - 1, j + 1);
          const double current = chainCost(v, clear, band, i, tail, has_direction, incoming);
          // The plain move turns while it drives. heading_forward also tries turning on
          // the spot to face the move first, which the plain move would charge as blind.
          std::vector<std::vector<Pose2>> runs{{v[i], v[j]}};
          if (params_.mode == MotionMode::kHeadingForward) {
            std::vector<Pose2> facing = facingRun(v[i], v[j]);
            if (!facing.empty()) {
              runs.push_back(std::move(facing));
            }
          }
          double best = current;
          std::vector<Pose2> best_run;
          std::vector<double> best_clear;
          std::vector<double> best_band;
          for (const auto & run : runs) {
            std::vector<Pose2> chain = run;
            std::vector<double> chain_clear(run.size() - 1, 0.0);
            std::vector<double> chain_band(run.size() - 1, 0.0);
            if (tail > j) {
              chain.push_back(v[tail]);
              chain_clear.push_back(clear[j]);
              chain_band.push_back(band[j]);
            }
            if (chainCost(chain, chain_clear, chain_band, 0, chain.size() - 1, has_direction,
              incoming) >= best)
            {
              continue;
            }
            bool free = true;
            for (size_t k = 0; free && k + 1 < run.size(); ++k) {
              const Sweep line = sweep(run[k], run[k + 1]);
              // A far shortcut is taken only where the whole body stays off inflation.
              free = line.free && (!far || (line.clearance <= 0.0 && line.band <= 0.0));
              chain_clear[k] = line.clearance;
              chain_band[k] = line.band;
            }
            if (!free) {
              continue;
            }
            const double cost = chainCost(
              chain, chain_clear, chain_band, 0, chain.size() - 1, has_direction, incoming);
            if (cost >= best) {
              continue;
            }
            best = cost;
            best_run = run;
            best_clear.assign(chain_clear.begin(), chain_clear.begin() + (run.size() - 1));
            best_band.assign(chain_band.begin(), chain_band.begin() + (run.size() - 1));
          }
          if (best_run.empty()) {
            continue;
          }
          v.erase(v.begin() + i + 1, v.begin() + j);
          v.insert(v.begin() + i + 1, best_run.begin() + 1, best_run.end() - 1);
          clear.erase(clear.begin() + i, clear.begin() + j);
          clear.insert(clear.begin() + i, best_clear.begin(), best_clear.end());
          band.erase(band.begin() + i, band.begin() + j);
          band.insert(band.begin() + i, best_band.begin(), best_band.end());
          break;
        }
        if (i + 1 >= v.size()) {
          break;
        }
        const double dx = v[i + 1].x - v[i].x;
        const double dy = v[i + 1].y - v[i].y;
        if (std::hypot(dx, dy) > 1e-6) {
          incoming = std::atan2(dy, dx);
          has_direction = true;
        }
      }
    }
  }

  // a -> b as turn on the spot, drive facing b, turn to b's heading. Empty when that is
  // no different from the plain move.
  static std::vector<Pose2> facingRun(const Pose2 & a, const Pose2 & b)
  {
    constexpr double kSame = 1e-3;
    if (std::hypot(b.x - a.x, b.y - a.y) < kSame) {
      return {};
    }
    const double direction = std::atan2(b.y - a.y, b.x - a.x);
    std::vector<Pose2> run{a};
    if (std::abs(wrapAngle(direction - a.yaw)) > kSame) {
      run.push_back({a.x, a.y, direction});
    }
    run.push_back({b.x, b.y, direction});
    if (std::abs(wrapAngle(b.yaw - direction)) > kSame) {
      run.push_back(b);
    }
    if (run.size() == 2) {
      return {};
    }
    return run;
  }

  // The route's corners without its turns on the spot, so heading_forward can round them.
  // Each corner carries the heading the move into it faces (backwards on a reverse move);
  // the start keeps its heading and the goal heading follows as a turn on the spot.
  static std::vector<Pose2> positionsOnly(const std::vector<Pose2> & v)
  {
    std::vector<Pose2> out;
    if (v.empty()) {
      return out;
    }
    out.push_back(v.front());
    for (size_t i = 1; i < v.size(); ++i) {
      const double dx = v[i].x - out.back().x;
      const double dy = v[i].y - out.back().y;
      if (std::hypot(dx, dy) < 1e-4) {
        continue;
      }
      const double direction = std::atan2(dy, dx);
      const double source = v[i - 1].yaw + 0.5 * wrapAngle(v[i].yaw - v[i - 1].yaw);
      const bool backwards = motionAngle(direction, source) > kPi / 2.0;
      out.push_back({v[i].x, v[i].y, backwards ? wrapAngle(direction + kPi) : direction});
    }
    if (out.size() > 1 && std::abs(wrapAngle(v.back().yaw - out.back().yaw)) > 1e-6) {
      out.push_back(v.back());
    }
    return out;
  }

  // Rounds corners between straight moves; a corner that cannot be rounded safely stays sharp.
  // With tangent set the arc faces along itself (heading_forward), else its heading is
  // interpolated between the corner's moves.
  std::vector<Pose2> roundCorners(const std::vector<Pose2> & v, bool tangent = false) const
  {
    if (v.size() < 3) {
      return v;
    }
    std::vector<Pose2> out;
    out.push_back(v.front());
    for (size_t i = 1; i + 1 < v.size(); ++i) {
      const double in_length = std::hypot(v[i].x - v[i - 1].x, v[i].y - v[i - 1].y);
      const double out_length = std::hypot(v[i + 1].x - v[i].x, v[i + 1].y - v[i].y);
      bool rounded = false;
      if (in_length > 1e-6 && out_length > 1e-6) {
        const double in_dir = std::atan2(v[i].y - v[i - 1].y, v[i].x - v[i - 1].x);
        const double out_dir = std::atan2(v[i + 1].y - v[i].y, v[i + 1].x - v[i].x);
        if (std::abs(wrapAngle(out_dir - in_dir)) > 0.05) {
          double radius = std::min({params_.corner_radius, 0.5 * in_length, 0.5 * out_length});
          for (int attempt = 0; attempt < 2 && !rounded; ++attempt, radius *= 0.5) {
            const std::vector<Pose2> arc =
              cornerArc(v[i - 1], v[i], v[i + 1], radius, in_length, out_length, tangent);
            bool ok = !arc.empty();
            for (size_t p = 0; ok && p < arc.size(); ++p) {
              ok = poseFree(arc[p]);
            }
            if (ok) {
              out.insert(out.end(), arc.begin(), arc.end());
              rounded = true;
            }
          }
        }
      }
      if (!rounded) {
        out.push_back(v[i]);
      }
    }
    out.push_back(v.back());
    return out;
  }

  std::vector<Pose2> cornerArc(
    const Pose2 & a, const Pose2 & b, const Pose2 & c, double radius, double in_length,
    double out_length, bool tangent) const
  {
    const double in_t = 1.0 - radius / in_length;
    const double out_t = radius / out_length;
    const Pose2 p0{
      a.x + in_t * (b.x - a.x), a.y + in_t * (b.y - a.y), a.yaw + in_t * wrapAngle(b.yaw - a.yaw)};
    const Pose2 p2{
      b.x + out_t * (c.x - b.x), b.y + out_t * (c.y - b.y), b.yaw + out_t * wrapAngle(c.yaw - b.yaw)};
    const int steps = std::max(2, static_cast<int>(std::ceil(2.0 * radius / params_.pose_spacing)));
    const double dyaw = wrapAngle(p2.yaw - p0.yaw);
    std::vector<Pose2> arc;
    arc.reserve(steps + 1);
    for (int i = 0; i <= steps; ++i) {
      const double t = static_cast<double>(i) / steps;
      const double u = 1.0 - t;
      arc.push_back({
        u * u * p0.x + 2.0 * u * t * b.x + t * t * p2.x,
        u * u * p0.y + 2.0 * u * t * b.y + t * t * p2.y,
        p0.yaw + t * dyaw});
      if (tangent) {
        const double tx = u * (b.x - p0.x) + t * (p2.x - b.x);
        const double ty = u * (b.y - p0.y) + t * (p2.y - b.y);
        const bool backwards = motionAngle(std::atan2(b.y - a.y, b.x - a.x), b.yaw) > kPi / 2.0;
        arc.back().yaw = wrapAngle(std::atan2(ty, tx) + (backwards ? kPi : 0.0));
      }
    }
    return arc;
  }

  // With hold_yaw every pose of a move takes the heading of the move's end instead of
  // turning along it: positionsOnly's corners carry the heading their move faces.
  std::vector<Pose2> densify(const std::vector<Pose2> & v, bool hold_yaw = false) const
  {
    std::vector<Pose2> out;
    if (v.empty()) {
      return out;
    }
    out.push_back(v.front());
    for (size_t i = 0; i + 1 < v.size(); ++i) {
      const double distance = std::hypot(v[i + 1].x - v[i].x, v[i + 1].y - v[i].y);
      const double dyaw = wrapAngle(v[i + 1].yaw - v[i].yaw);
      const int steps = static_cast<int>(std::ceil(
          std::max(distance / params_.pose_spacing, std::abs(dyaw) / params_.pose_yaw_spacing)));
      for (int s = 1; s <= steps; ++s) {
        const double t = static_cast<double>(s) / steps;
        out.push_back({
          v[i].x + t * (v[i + 1].x - v[i].x), v[i].y + t * (v[i + 1].y - v[i].y),
          hold_yaw ? v[i + 1].yaw : wrapAngle(v[i].yaw + t * dyaw)});
      }
    }
    return out;
  }

  // heading_forward: every pose faces along its travel (away from it on a reverse
  // escape). Where the travel direction jumps the chassis turns on the spot, and at
  // the end it turns to the requested heading. Where there is no room to turn or to face
  // the travel, the search's own pose is kept: it fits and stays within its tolerance.
  std::vector<Pose2> faceTravel(const std::vector<Pose2> & poses) const
  {
    if (poses.size() < 2) {
      return poses;
    }
    std::vector<Pose2> out{poses.front()};
    const auto turnTo = [&](double yaw) {
        const Pose2 from = out.back();
        const double turn = wrapAngle(yaw - from.yaw);
        const int steps = static_cast<int>(std::ceil(std::abs(turn) / params_.pose_yaw_spacing));
        std::vector<Pose2> turning;
        for (int s = 1; s <= steps; ++s) {
          turning.push_back({from.x, from.y, wrapAngle(from.yaw + turn * s / steps)});
          if (!poseFree(turning.back())) {
            return false;
          }
        }
        out.insert(out.end(), turning.begin(), turning.end());
        return true;
      };
    for (size_t i = 1; i < poses.size(); ++i) {
      const Pose2 & a = poses[i - 1];
      const Pose2 & b = poses[i];
      if (std::hypot(b.x - a.x, b.y - a.y) < 1e-4) {
        continue;  // the search's own turn on the spot; it is redone where needed
      }
      const double direction = std::atan2(b.y - a.y, b.x - a.x);
      const bool backwards = motionAngle(direction, b.yaw) > kPi / 2.0;
      const Pose2 facing{b.x, b.y, backwards ? wrapAngle(direction + kPi) : direction};
      // Small changes, like the steps of a rounded corner, turn while moving.
      const bool turned =
        std::abs(wrapAngle(facing.yaw - out.back().yaw)) <= params_.forward_tolerance ||
        turnTo(facing.yaw);
      out.push_back(turned && poseFree(facing) ? facing : b);
    }
    if (!turnTo(poses.back().yaw)) {
      out.push_back(poses.back());
    }
    return out;
  }

  bool acceptable(const std::vector<Pose2> & poses) const
  {
    return std::all_of(
      poses.begin(), poses.end(), [this](const Pose2 & pose) {return poseFree(pose);});
  }

  // Metres of the route driven outside the perception sector.
  double blindDistance(const std::vector<Pose2> & poses) const
  {
    double distance = 0.0;
    for (size_t i = 1; i < poses.size(); ++i) {
      if (moveCost(poses[i - 1], poses[i], 0.0, params_.motion).forbidden) {
        distance += std::hypot(poses[i].x - poses[i - 1].x, poses[i].y - poses[i - 1].y);
      }
    }
    return distance;
  }

  double finalCost(const std::vector<Pose2> & poses) const
  {
    std::vector<double> costs;
    costs.reserve(poses.size());
    double banded = 0.0;
    for (size_t i = 0; i + 1 < poses.size(); ++i) {
      costs.push_back(0.5 * (clearance(poses[i]) + clearance(poses[i + 1])));
      banded += bandCost(poses[i], poses[i + 1]);
    }
    return openflex_nav_core::pathCost(poses, costs, params_.motion).total() + banded;
  }

private:
  const Se2Search & owner_;
  const GridView & grid_;
  const std::vector<FootprintSample> & samples_;
  double inscribed_;
  double circumscribed_;
  Pose2 start_;
  const SearchParams & params_;
  Clock::time_point began_;
  std::vector<float> distance_;
  openflex_nav_core::LethalGridIndex collision_index_;
  std::vector<float> heuristic_;
  bool overlap_{false};
};

}  // namespace

void Se2Search::setFootprint(const std::vector<FootprintSample> & footprint)
{
  footprint_ = footprint;
  samples_ = openflex_nav_core::clearanceSamples(footprint);
  // The outline may be concave (wheel pods), so radii come from the outline itself.
  outline_.assign(footprint);
  inscribed_ = outline_.valid() ? outline_.inscribed() : 0.0;
  circumscribed_ = outline_.radius;
}

bool Se2Search::outlineHitsLethal(
  const GridView & grid, const Pose2 & pose, bool allow_unknown,
  const openflex_nav_core::LethalGridIndex * index) const
{
  openflex_nav_core::LethalGridIndex local_index;
  if (!index) {
    local_index.rebuild(grid.cells, grid.width, grid.height);
    index = &local_index;
  }
  return openflex_nav_core::polygonBlocked(
    {grid.width, grid.height, grid.resolution, grid.origin_x, grid.origin_y,
      pose.x, pose.y, pose.yaw, &outline_}, *index, grid.cells, allow_unknown);
}

SearchResult Se2Search::plan(
  const GridView & grid, const Pose2 & start, const Pose2 & goal, const SearchParams & requested)
{
  SearchResult result;
  // Already at the goal: this is a final correction, not a drive. Looping around to avoid
  // backing up a few centimetres would be worse than the backing up.
  SearchParams params = requested;
  if (params.mode == MotionMode::kHeadingForward) {
    params.motion = openflex_nav_core::headingForwardParams(
      params.motion, params.forward_tolerance, params.forward_off_axis_speed,
      params.forward_off_axis_penalty);
  }
  if (std::hypot(goal.x - start.x, goal.y - start.y) <= params.escape_distance) {
    params.motion.visible_angle = kPi;
    params.mode = MotionMode::kOmni;
  }
  const bool forward = params.mode == MotionMode::kHeadingForward;
  int unused_x, unused_y;
  if (!grid.toCell(start.x, start.y, unused_x, unused_y)) {
    result.error = "start_off_map";
    return result;
  }
  if (!grid.toCell(goal.x, goal.y, unused_x, unused_y)) {
    result.error = "goal_off_map";
    return result;
  }
  Planner planner(*this, grid, samples_, inscribed_, circumscribed_, start, params);
  result.start_overlaps = planner.startOverlaps();
  if (result.start_overlaps) {
    result.error = "start_in_collision";
    return result;
  }

  // An occupied goal is not a reason to give up: drive to the nearest pose that fits.
  Pose2 target = goal;
  if (!planner.poseFree(target)) {
    if (!planner.nearestFreeGoal(goal, target)) {
      result.error = "goal_in_collision";
      return result;
    }
    result.goal_moved = true;
  }
  result.goal = target;

  planner.buildHeuristic(target);
  if (planner.heuristicAt(start.x, start.y) == kInfinity) {
    result.error = "no_route";
    return result;
  }

  for (const double step : {params.search_step, params.fine_search_step}) {
    if (planner.outOfTime()) {
      break;
    }
    result.search_step = step;
    const std::vector<Pose2> lattice = planner.search(target, step, result.expansions);
    if (lattice.empty()) {
      continue;
    }
    std::vector<Pose2> straight = lattice;
    planner.shortcut(straight);
    // Construct smooth, straight and lattice candidates; exact checks reject unsafe shapes. In
    // heading_forward a route that cannot face its travel everywhere still keeps the
    // search's heading, which stays within forward_tolerance of it.
    std::vector<std::vector<Pose2>> candidates;
    if (forward) {
      candidates.push_back(planner.faceTravel(
          planner.densify(planner.roundCorners(planner.positionsOnly(straight), true), true)));
      for (const auto & shape : {straight, lattice}) {
        candidates.push_back(planner.faceTravel(planner.densify(shape)));
      }
    }
    for (const auto & shape : {planner.roundCorners(straight), straight, lattice}) {
      candidates.push_back(planner.densify(shape));
    }
    // Rounding used to win merely by being first and collision-free, even
    // when it cut into a high-cost corner and undid the search's clearance
    // choice. In omni mode compare all legal shapes with the SAME final cost.
    // The explicit heading_forward mode retains its facing-shape priority.
    for (auto & poses : candidates) {
      if (!planner.acceptable(poses)) {continue;}
      const double cost = planner.finalCost(poses);
      if (!result.found || cost < result.cost - 1e-6) {
        result.cost = cost;
        result.blind_distance = planner.blindDistance(poses);
        result.poses = std::move(poses);
        result.found = true;
      }
      if (forward) {return result;}
    }
    if (result.found) {return result;}
  }
  result.error = planner.outOfTime() ? "out_of_time" : "no_path";
  return result;
}

}  // namespace openflex_se2_planner
