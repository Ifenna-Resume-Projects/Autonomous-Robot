#ifndef PERCEPTION__CLOUD_FILTER_HPP_
#define PERCEPTION__CLOUD_FILTER_HPP_

#include <cstdint>

#include "sensor_msgs/msg/point_cloud2.hpp"

namespace perception
{

// Settings for one filtering pass. All distances are in metres and are
// measured in the frame the cloud is already in (the caller transforms first).
struct FilterParams
{
  double min_z{0.05};             // drop points lower than this (the floor)
  double max_z{1.80};             // drop points higher than this (the ceiling)
  double min_range{0.25};         // drop points closer than this, horizontally
  double max_range{4.0};          // drop points further than this, horizontally
  double voxel_leaf_size{0.04};   // edge length of one voxel cube
};

// Pack three voxel indices into one 64-bit key (21 bits each).
std::uint64_t voxelKey(int ix, int iy, int iz);

// Remove NaN/inf points, apply the height and range limits, then keep one
// point (the centroid) per occupied voxel. The input must contain float32
// "x", "y" and "z" fields. The result is an unorganised xyz cloud with the
// same header as the input. Throws std::invalid_argument if
// voxel_leaf_size <= 0.
sensor_msgs::msg::PointCloud2 filterCloud(
  const sensor_msgs::msg::PointCloud2 & cloud, const FilterParams & params);

}  // namespace perception

#endif  // PERCEPTION__CLOUD_FILTER_HPP_
