#pragma once

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <vector>

#include <pcl/kdtree/kdtree_flann.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

namespace openflex_livox_preprocessor
{

// Radius outlier removal whose radius grows with the sensor range. Livox point
// spacing grows with range, so a fixed radius deletes most real returns beyond a
// few metres (measured: 2-5 m kept 32 %, 8 m and beyond almost nothing), leaving
// ICP with floor only in large spaces. A point is kept when at least
// min_neighbors other points lie within max(base_radius, range_ratio * range).
// Closer than near_range the rule is stricter: near_min_neighbors within
// base_radius. Near returns are dense, and single stray returns there are the
// noise that reaches the costmap.

inline std::vector<uint8_t> adaptive_radius_keep(
  const pcl::PointCloud<pcl::PointXYZ>::ConstPtr & cloud,
  const std::vector<double> & ranges, double base_radius, double range_ratio,
  int min_neighbors, double near_range = 0.0, int near_min_neighbors = 0)
{
  std::vector<uint8_t> keep(cloud->size(), 0);
  if (cloud->empty() || ranges.size() != cloud->size()) {
    return keep;
  }
  pcl::KdTreeFLANN<pcl::PointXYZ> tree;
  tree.setInputCloud(cloud);
  std::vector<int> indices;
  std::vector<float> squared_distances;
  for (std::size_t i = 0; i < cloud->size(); ++i) {
    const bool near = ranges[i] < near_range;
    const double radius = near ? base_radius : std::max(base_radius, range_ratio * ranges[i]);
    const int needed = near ? std::max(min_neighbors, near_min_neighbors) : min_neighbors;
    // The query point finds itself, so ask for one more than the neighbours needed.
    const int found = tree.radiusSearch(
      cloud->points[i], radius, indices, squared_distances, needed + 1);
    keep[i] = found - 1 >= needed ? 1 : 0;
  }
  return keep;
}

}  // namespace openflex_livox_preprocessor
