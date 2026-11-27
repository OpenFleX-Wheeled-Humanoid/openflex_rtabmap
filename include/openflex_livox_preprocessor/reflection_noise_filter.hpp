#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <unordered_map>
#include <utility>
#include <vector>

#include <Eigen/Eigenvalues>
#include <pcl/kdtree/kdtree_flann.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

namespace openflex_livox_preprocessor::reflection_noise_filter
{

struct PointXYZ
{
  double x;
  double y;
  double z;
};

struct Result
{
  std::vector<uint8_t> keep_mask;
  std::size_t rejected_suspect_count{};
  std::size_t direction_review_count{};
  std::size_t direction_kept_geometry{};
  std::size_t direction_kept_unknown{};
  std::size_t direction_rejected{};
  std::size_t direction_kept_anchored_plane{};
  std::size_t direction_kept_reference_plane{};
  std::size_t direction_kept_line{};
  std::size_t direction_kept_small_face{};
};

// Points are reviewed only between 0.10 m and max_range from the sensor; points
// outside that band are always kept.
inline Result filter_reflection_noise(
  const std::vector<PointXYZ> & points, double max_range = 2.0)
{
  constexpr double kPi = 3.14159265358979323846;
  constexpr int kAzimuthCount = 360;
  constexpr int kElevationCount = 180;
  constexpr int kWindowRadius = 2;
  constexpr double kMinRange = 0.10;
  const double kMaxRange = max_range;
  constexpr double kRangeTolerance = 0.04;
  constexpr double kRelativeRangeTolerance = 0.02;
  constexpr std::size_t kMinObservedCells = 1;
  constexpr std::size_t kMinSupportCells = 4;
  constexpr double kMinSupportFraction = 0.58;
  constexpr std::size_t kReviewMinSectors = 3;
  constexpr double kReviewLowSectorBalance = 0.65;
  constexpr double kReviewStrongBalance = 0.85;
  constexpr double kMinAnchorFraction = 0.125;
  constexpr double kReferenceResidual = 0.02;
  constexpr double kReferenceMaxCurvature = 0.10;
  constexpr double kReferenceRadius = 0.12;
  constexpr double kCompactFaceRadius = 0.04;
  constexpr double kCompactFaceResidual = 0.003;
  constexpr double kCompactFaceCurvature = 0.03;
  constexpr double kProtectRadius = 0.015;
  constexpr std::size_t kProtectMinNeighbors = 10;
  constexpr int kNormalNeighbors = 8;
  constexpr double kNormalMaxRadius = 0.12;
  constexpr double kNormalMinRayCosine = 0.60;
  constexpr double kNormalMaxCurvature = 0.25;

  Result result;
  result.keep_mask.assign(points.size(), 0);
  if (points.empty()) {
    return result;
  }

  std::vector<double> ranges(points.size(), std::numeric_limits<double>::quiet_NaN());
  std::vector<int> azimuth_bins(points.size(), -1);
  std::vector<int> elevation_bins(points.size(), -1);
  std::vector<int> context_indices;
  context_indices.reserve(points.size());
  std::unordered_map<int, std::vector<double>> ranges_by_cell;
  ranges_by_cell.reserve(points.size());

  for (std::size_t i = 0; i < points.size(); ++i) {
    const auto & point = points[i];
    if (!std::isfinite(point.x) || !std::isfinite(point.y) || !std::isfinite(point.z)) {
      continue;
    }
    const double range = std::sqrt(point.x * point.x + point.y * point.y + point.z * point.z);
    if (!std::isfinite(range) || range <= 1e-6) {
      continue;
    }

    ranges[i] = range;
    result.keep_mask[i] = 1;
    context_indices.push_back(static_cast<int>(i));

    const double azimuth = std::atan2(point.y, point.x);
    const double elevation = std::atan2(point.z, std::hypot(point.x, point.y));
    int azimuth_bin = static_cast<int>(std::floor(
        (azimuth + kPi) * kAzimuthCount / (2.0 * kPi)));
    azimuth_bin = ((azimuth_bin % kAzimuthCount) + kAzimuthCount) % kAzimuthCount;
    const int elevation_bin = std::clamp(
      static_cast<int>(std::floor(
        (elevation + kPi / 2.0) * kElevationCount / kPi)),
      0, kElevationCount - 1);
    azimuth_bins[i] = azimuth_bin;
    elevation_bins[i] = elevation_bin;
    ranges_by_cell[elevation_bin * kAzimuthCount + azimuth_bin].push_back(range);
  }

  for (auto & entry : ranges_by_cell) {
    std::sort(entry.second.begin(), entry.second.end());
  }

  std::vector<uint16_t> observed(points.size(), 0);
  std::vector<uint16_t> support(points.size(), 0);
  std::vector<uint8_t> sector_count(points.size(), 0);
  std::vector<double> support_fraction(points.size(), 0.0);
  std::vector<double> directional_balance(points.size(), 1.0);
  std::vector<uint8_t> directional_review(points.size(), 0);
  std::vector<int> candidate_indices;
  for (const int index : context_indices) {
    const auto i = static_cast<std::size_t>(index);
    const double query_range = ranges[i];
    if (query_range < kMinRange || query_range > kMaxRange) {
      continue;
    }

    std::size_t observed_count = 0;
    std::size_t support_count = 0;
    uint16_t sector_bits = 0;
    double direction_x = 0.0;
    double direction_y = 0.0;
    const double tolerance = std::max(kRangeTolerance, kRelativeRangeTolerance * query_range);
    for (int delta_elevation = -kWindowRadius; delta_elevation <= kWindowRadius;
      ++delta_elevation)
    {
      const int neighbor_elevation = elevation_bins[i] + delta_elevation;
      if (neighbor_elevation < 0 || neighbor_elevation >= kElevationCount) {
        continue;
      }
      for (int delta_azimuth = -kWindowRadius; delta_azimuth <= kWindowRadius;
        ++delta_azimuth)
      {
        if (delta_elevation == 0 && delta_azimuth == 0) {
          continue;
        }
        const int neighbor_azimuth =
          (azimuth_bins[i] + delta_azimuth + kAzimuthCount) % kAzimuthCount;
        const int cell = neighbor_elevation * kAzimuthCount + neighbor_azimuth;
        const auto found = ranges_by_cell.find(cell);
        if (found == ranges_by_cell.end()) {
          continue;
        }

        ++observed_count;
        const auto & cell_ranges = found->second;
        const auto upper = std::lower_bound(cell_ranges.begin(), cell_ranges.end(), query_range);
        const bool has_upper = upper != cell_ranges.end();
        const bool has_lower = upper != cell_ranges.begin();
        const bool upper_matches = has_upper && std::abs(*upper - query_range) <= tolerance;
        const bool lower_matches = has_lower && std::abs(*(upper - 1) - query_range) <= tolerance;
        if (upper_matches || lower_matches) {
          ++support_count;
          const int sector = static_cast<int>(std::floor(
              (std::atan2(static_cast<double>(delta_elevation),
              static_cast<double>(delta_azimuth)) + kPi) / (kPi / 4.0))) % 8;
          sector_bits |= static_cast<uint16_t>(1U << sector);
          const double length = std::hypot(
            static_cast<double>(delta_azimuth), static_cast<double>(delta_elevation));
          direction_x += static_cast<double>(delta_azimuth) / length;
          direction_y += static_cast<double>(delta_elevation) / length;
        }
      }
    }

    observed[i] = static_cast<uint16_t>(observed_count);
    support[i] = static_cast<uint16_t>(support_count);
    if (observed_count > 0) {
      support_fraction[i] = static_cast<double>(support_count) /
        static_cast<double>(observed_count);
    }
    for (uint16_t bits = sector_bits; bits != 0; bits >>= 1U) {
      sector_count[i] += static_cast<uint8_t>(bits & 1U);
    }
    directional_balance[i] = std::hypot(direction_x, direction_y) /
      static_cast<double>(std::max<std::size_t>(support_count, 1));

    if (observed_count < kMinObservedCells) {
      continue;
    }
    const bool angular_support = support_count >= kMinSupportCells &&
      support_fraction[i] >= kMinSupportFraction;
    // Balance is concentration of unit cell offsets, not a noise probability.
    // Opposing support can occupy only two sectors without being suspicious.
    const bool low_sector_concentration = sector_count[i] < kReviewMinSectors &&
      directional_balance[i] > kReviewLowSectorBalance;
    const bool strong_concentration = directional_balance[i] > kReviewStrongBalance;
    const bool directional = angular_support &&
      (low_sector_concentration || strong_concentration);
    if (!angular_support || directional) {
      candidate_indices.push_back(index);
      directional_review[i] = directional ? 1 : 0;
      result.direction_review_count += directional ? 1U : 0U;
    }
  }

  if (candidate_indices.empty() || context_indices.empty()) {
    return result;
  }

  // Freeze before any deletions/protections; rescued points cannot add anchors.
  std::vector<uint8_t> anchors(points.size(), 0);
  for (const int index : context_indices) {
    const auto i = static_cast<std::size_t>(index);
    anchors[i] = observed[i] >= 4 && support[i] >= 4 &&
      support_fraction[i] >= kMinSupportFraction &&
      sector_count[i] >= 3 && directional_balance[i] <= 0.65 ? 1 : 0;
  }

  pcl::PointCloud<pcl::PointXYZ>::Ptr context_cloud(new pcl::PointCloud<pcl::PointXYZ>);
  context_cloud->points.reserve(context_indices.size());
  std::vector<int> context_position(points.size(), -1);
  for (const int index : context_indices) {
    const auto & point = points[static_cast<std::size_t>(index)];
    context_position[static_cast<std::size_t>(index)] =
      static_cast<int>(context_cloud->points.size());
    context_cloud->points.emplace_back(
      static_cast<float>(point.x), static_cast<float>(point.y), static_cast<float>(point.z));
  }
  context_cloud->width = static_cast<uint32_t>(context_cloud->points.size());
  context_cloud->height = 1;
  context_cloud->is_dense = true;

  pcl::KdTreeFLANN<pcl::PointXYZ> tree;
  tree.setInputCloud(context_cloud);
  std::vector<int> neighbor_indices;
  std::vector<float> squared_distances;
  std::vector<int> nearest_indices;
  std::vector<float> nearest_squared_distances;
  pcl::PointCloud<pcl::PointXYZ>::Ptr anchor_cloud(new pcl::PointCloud<pcl::PointXYZ>);
  for (const int index : context_indices) {
    if (anchors[static_cast<std::size_t>(index)]) {
      const auto & point = points[static_cast<std::size_t>(index)];
      anchor_cloud->points.emplace_back(
        static_cast<float>(point.x), static_cast<float>(point.y), static_cast<float>(point.z));
    }
  }
  anchor_cloud->width = static_cast<uint32_t>(anchor_cloud->points.size());
  anchor_cloud->height = 1;
  anchor_cloud->is_dense = true;
  pcl::KdTreeFLANN<pcl::PointXYZ> anchor_tree;
  if (anchor_cloud->size() >= kNormalNeighbors) {
    anchor_tree.setInputCloud(anchor_cloud);
  }

  auto fit_patch = [](const pcl::PointCloud<pcl::PointXYZ> & cloud,
      const std::vector<int> & indices, Eigen::Vector3d & center,
      Eigen::Vector3d & eigenvalues, Eigen::Matrix3d & eigenvectors) {
      if (indices.size() < 3) {
        return false;
      }
      center.setZero();
      for (const int neighbor_index : indices) {
        const auto & point = cloud.points[static_cast<std::size_t>(neighbor_index)];
        center += Eigen::Vector3d(point.x, point.y, point.z);
      }
      center /= static_cast<double>(indices.size());
      Eigen::Matrix3d covariance = Eigen::Matrix3d::Zero();
      for (const int neighbor_index : indices) {
        const auto & point = cloud.points[static_cast<std::size_t>(neighbor_index)];
        const Eigen::Vector3d delta = Eigen::Vector3d(point.x, point.y, point.z) - center;
        covariance.noalias() += delta * delta.transpose();
      }
      covariance /= static_cast<double>(indices.size());
      Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> solver(covariance);
      if (solver.info() != Eigen::Success) {
        return false;
      }
      eigenvalues = solver.eigenvalues();
      eigenvectors = solver.eigenvectors();
      return true;
    };

  for (const int index : candidate_indices) {
    const auto point_index = static_cast<std::size_t>(index);
    const int query_position = context_position[point_index];
    const auto & query = context_cloud->points[static_cast<std::size_t>(query_position)];
    uint8_t protection_flags = 0;

    neighbor_indices.clear();
    squared_distances.clear();
    tree.radiusSearch(query, kProtectRadius, neighbor_indices, squared_distances);
    std::size_t close_count = 0;
    for (const int neighbor_index : neighbor_indices) {
      if (neighbor_index != query_position) {
        ++close_count;
      }
    }
    if (close_count >= kProtectMinNeighbors) {
      protection_flags |= 1U;
    }

    nearest_indices.clear();
    nearest_squared_distances.clear();
    double anchor_fraction = 0.0;
    bool original_plane = false;
    if (context_cloud->size() >= kNormalNeighbors &&
      tree.nearestKSearch(query, kNormalNeighbors, nearest_indices,
        nearest_squared_distances) == kNormalNeighbors)
    {
      std::size_t anchor_neighbors = 0;
      for (const int neighbor_index : nearest_indices) {
        const int original_index = context_indices[static_cast<std::size_t>(neighbor_index)];
        anchor_neighbors += anchors[static_cast<std::size_t>(original_index)] ? 1U : 0U;
      }
      anchor_fraction = static_cast<double>(anchor_neighbors) / kNormalNeighbors;

      Eigen::Vector3d center;
      Eigen::Vector3d eigenvalues;
      Eigen::Matrix3d eigenvectors;
      const std::vector<int> patch_indices(nearest_indices.begin(), nearest_indices.end());
      if (fit_patch(*context_cloud, patch_indices, center, eigenvalues, eigenvectors)) {
        const auto & original = points[point_index];
        const Eigen::Vector3d ray(original.x, original.y, original.z);
        const double eigenvalue_sum = eigenvalues.sum();
        const double curvature = eigenvalues[0] / std::max(eigenvalue_sum, 1e-15);
        const double alignment = std::abs(eigenvectors.col(0).dot(ray.normalized()));
        const double farthest = std::sqrt(*std::max_element(
            nearest_squared_distances.begin(), nearest_squared_distances.end()));
        original_plane = eigenvalues[1] > 1e-10 && farthest <= kNormalMaxRadius &&
          curvature <= kNormalMaxCurvature && alignment >= kNormalMinRayCosine;
      }
    }

    const int local_k = std::min<int>(kNormalNeighbors + 1,
      static_cast<int>(context_cloud->size()));
    std::vector<int> local_indices;
    std::vector<float> local_squared_distances;
    std::size_t independent_anchor_count = 0;
    bool line_ok = false;
    bool small_face = false;
    if (local_k >= 4 && tree.nearestKSearch(
        query, local_k, nearest_indices, nearest_squared_distances) == local_k)
    {
      local_indices.reserve(static_cast<std::size_t>(local_k - 1));
      local_squared_distances.reserve(static_cast<std::size_t>(local_k - 1));
      for (std::size_t neighbor = 0; neighbor < nearest_indices.size(); ++neighbor) {
        if (nearest_indices[neighbor] == query_position) {
          continue;
        }
        local_indices.push_back(nearest_indices[neighbor]);
        local_squared_distances.push_back(nearest_squared_distances[neighbor]);
      }
      if (local_indices.size() > static_cast<std::size_t>(local_k - 1)) {
        local_indices.resize(static_cast<std::size_t>(local_k - 1));
        local_squared_distances.resize(static_cast<std::size_t>(local_k - 1));
      }
      // local_indices excludes query; the ordinary anchor_fraction above is
      // intentionally unchanged, including its original fitted neighborhood.
      for (const int neighbor_index : local_indices) {
        const int original_index = context_indices[static_cast<std::size_t>(neighbor_index)];
        independent_anchor_count += anchors[static_cast<std::size_t>(original_index)] ? 1U : 0U;
      }

      Eigen::Vector3d center;
      Eigen::Vector3d eigenvalues;
      Eigen::Matrix3d eigenvectors;
      if (fit_patch(*context_cloud, local_indices, center, eigenvalues, eigenvectors)) {
        const auto & original = points[point_index];
        const Eigen::Vector3d query_xyz(original.x, original.y, original.z);
        const Eigen::Vector3d offset = query_xyz - center;
        const double eigenvalue_sum = eigenvalues.sum();
        const double curvature = eigenvalues[0] / std::max(eigenvalue_sum, 1e-15);
        const Eigen::Vector3d normal = eigenvectors.col(0);
        const double ray_alignment = std::abs(normal.dot(query_xyz.normalized()));
        const double farthest = local_squared_distances.empty() ?
          std::numeric_limits<double>::infinity() :
          std::sqrt(*std::max_element(
            local_squared_distances.begin(), local_squared_distances.end()));

        const Eigen::Vector3d axis = eigenvectors.col(2);
        const double along = offset.dot(axis);
        const double residual = (offset - along * axis).norm();
        double min_projection = std::numeric_limits<double>::infinity();
        double max_projection = -std::numeric_limits<double>::infinity();
        for (const int neighbor_index : local_indices) {
          const auto & neighbor = context_cloud->points[
            static_cast<std::size_t>(neighbor_index)];
          const Eigen::Vector3d centered =
            Eigen::Vector3d(neighbor.x, neighbor.y, neighbor.z) - center;
          const double projection = centered.dot(axis);
          min_projection = std::min(min_projection, projection);
          max_projection = std::max(max_projection, projection);
        }
        line_ok = eigenvalues[2] > 1e-9 &&
          eigenvalues[1] / std::max(eigenvalues[2], 1e-15) < 0.02 &&
          farthest <= 0.08 && residual <= 0.003 &&
          along >= min_projection - 0.01 && along <= max_projection + 0.01;

        const double compact_residual = std::abs(offset.dot(normal));
        const double compact_curvature = eigenvalues[1] > 1e-10 ? curvature :
          std::numeric_limits<double>::infinity();
        small_face = farthest <= kCompactFaceRadius &&
          compact_residual <= kCompactFaceResidual &&
          compact_curvature <= kCompactFaceCurvature && ray_alignment >= 0.75;
      }
    }

    bool independent_plane = false;
    if (anchor_cloud->size() >= kNormalNeighbors &&
      anchor_tree.nearestKSearch(query, kNormalNeighbors, nearest_indices,
        nearest_squared_distances) == kNormalNeighbors)
    {
      Eigen::Vector3d center;
      Eigen::Vector3d eigenvalues;
      Eigen::Matrix3d eigenvectors;
      const std::vector<int> patch_indices(nearest_indices.begin(), nearest_indices.end());
      if (fit_patch(*anchor_cloud, patch_indices, center, eigenvalues, eigenvectors)) {
        const auto & original = points[point_index];
        const Eigen::Vector3d query_xyz(original.x, original.y, original.z);
        const Eigen::Vector3d normal = eigenvectors.col(0);
        const Eigen::Vector3d offset = query_xyz - center;
        const double eigenvalue_sum = eigenvalues.sum();
        const double residual = std::abs(offset.dot(normal));
        const double curvature = eigenvalues[0] / std::max(eigenvalue_sum, 1e-15);
        const double farthest = std::sqrt(*std::max_element(
            nearest_squared_distances.begin(), nearest_squared_distances.end()));
        const double alignment = std::abs(normal.dot(query_xyz.normalized()));
        bool covered = eigenvalues[1] > 1e-10;
        for (int tangent = 1; tangent <= 2 && covered; ++tangent) {
          const Eigen::Vector3d basis = eigenvectors.col(tangent);
          double min_projection = std::numeric_limits<double>::infinity();
          double max_projection = -std::numeric_limits<double>::infinity();
          for (const int neighbor_index : patch_indices) {
            const auto & neighbor = anchor_cloud->points[
              static_cast<std::size_t>(neighbor_index)];
            const double projection = (Eigen::Vector3d(neighbor.x, neighbor.y, neighbor.z) -
              center).dot(basis);
            min_projection = std::min(min_projection, projection);
            max_projection = std::max(max_projection, projection);
          }
          const double query_projection = offset.dot(basis);
          covered = query_projection >= min_projection - 0.01 &&
            query_projection <= max_projection + 0.01;
        }
        independent_plane = covered && farthest <= kReferenceRadius &&
          curvature <= kReferenceMaxCurvature && residual <= kReferenceResidual &&
          alignment >= kNormalMinRayCosine;
      }
    }

    const bool anchored_original_plane = original_plane &&
      anchor_fraction >= kMinAnchorFraction;
    // Density alone is insufficient for concentrated angular support. Retain
    // the original plane fit, but require two independent frozen anchor votes.
    const bool direction_local_plane = original_plane &&
      local_indices.size() == kNormalNeighbors && independent_anchor_count >= 2;
    const bool direction_geometry = direction_local_plane || independent_plane ||
      line_ok || small_face;
    const bool old_geometry = (protection_flags & 1U) != 0 || anchored_original_plane ||
      independent_plane || line_ok || small_face;
    const bool protect = directional_review[point_index] ? direction_geometry : old_geometry;
    if (directional_review[point_index] && direction_geometry) {
      ++result.direction_kept_geometry;
      result.direction_kept_anchored_plane += direction_local_plane ? 1U : 0U;
      result.direction_kept_reference_plane += independent_plane ? 1U : 0U;
      result.direction_kept_line += line_ok ? 1U : 0U;
      result.direction_kept_small_face += small_face ? 1U : 0U;
    }
    if (protect) {
      continue;
    }

    const std::size_t unmatching_observations =
      static_cast<std::size_t>(observed[point_index] - support[point_index]);
    if (directional_review[point_index] && unmatching_observations < 2) {
      // Missing angular cells are UNKNOWN, not observed free space.
      ++result.direction_kept_unknown;
      continue;
    }

    result.keep_mask[point_index] = 0;
    ++result.rejected_suspect_count;
    result.direction_rejected += directional_review[point_index] ? 1U : 0U;
  }

  return result;
}

}  // namespace openflex_livox_preprocessor::reflection_noise_filter
