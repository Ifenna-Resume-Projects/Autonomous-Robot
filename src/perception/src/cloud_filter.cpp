#include "perception/cloud_filter.hpp"

#include <cmath>
#include <stdexcept>
#include <unordered_map>

#include "sensor_msgs/point_cloud2_iterator.hpp"

namespace perception
{

namespace
{

// Running total of every point that fell into one voxel.
// sum / count at the end gives the centroid (average position).
struct VoxelSum
{
  double x{0.0};
  double y{0.0};
  double z{0.0};
  std::uint32_t count{0};
};

}  // namespace

std::uint64_t voxelKey(int ix, int iy, int iz)
{
  // Shift each index from [-2^20, 2^20) up to [0, 2^21) so it is never
  // negative, keep 21 bits, and place x, y, z side by side in one integer.
  constexpr std::int64_t kOffset = std::int64_t{1} << 20;
  constexpr std::uint64_t kMask = (std::uint64_t{1} << 21) - 1;
  const auto ux = static_cast<std::uint64_t>(ix + kOffset) & kMask;
  const auto uy = static_cast<std::uint64_t>(iy + kOffset) & kMask;
  const auto uz = static_cast<std::uint64_t>(iz + kOffset) & kMask;
  return (ux << 42) | (uy << 21) | uz;
}

sensor_msgs::msg::PointCloud2 filterCloud(
  const sensor_msgs::msg::PointCloud2 & cloud, const FilterParams & params,
  const tf2::Transform & to_target)
{
  if (params.voxel_leaf_size <= 0.0) {
    throw std::invalid_argument("voxel_leaf_size must be greater than 0");
  }

  // Compare squared distances so no square root is needed per point.
  const double min_r2 = params.min_range * params.min_range;
  const double max_r2 = params.max_range * params.max_range;
  const double inv_leaf = 1.0 / params.voxel_leaf_size;

  std::unordered_map<std::uint64_t, VoxelSum> voxels;

  sensor_msgs::PointCloud2ConstIterator<float> it_x(cloud, "x");
  sensor_msgs::PointCloud2ConstIterator<float> it_y(cloud, "y");
  sensor_msgs::PointCloud2ConstIterator<float> it_z(cloud, "z");

  for (; it_x != it_x.end(); ++it_x, ++it_y, ++it_z) {
    // Pixels where the camera saw nothing arrive as NaN or inf.
    if (!std::isfinite(*it_x) || !std::isfinite(*it_y) || !std::isfinite(*it_z)) {
      continue;
    }

    // Camera frame -> target frame: p' = R * p + t.
    const tf2::Vector3 p = to_target * tf2::Vector3(*it_x, *it_y, *it_z);
    const double x = p.x();
    const double y = p.y();
    const double z = p.z();

    // Height: keep only the band between the floor and the ceiling limit.
    if (z < params.min_z || z > params.max_z) {
      continue;
    }
    // Range: horizontal distance from the frame origin, r^2 = x^2 + y^2.
    const double r2 = x * x + y * y;
    if (r2 < min_r2 || r2 > max_r2) {
      continue;
    }

    // Voxel index. floor() rounds toward -infinity, so -0.01 lands in cube -1
    // and +0.01 in cube 0 (a plain int cast would put both in cube 0).
    const int ix = static_cast<int>(std::floor(x * inv_leaf));
    const int iy = static_cast<int>(std::floor(y * inv_leaf));
    const int iz = static_cast<int>(std::floor(z * inv_leaf));

    VoxelSum & v = voxels[voxelKey(ix, iy, iz)];
    v.x += x;
    v.y += y;
    v.z += z;
    ++v.count;
  }

  // Build the output: one point per voxel, fields x, y, z (float32).
  sensor_msgs::msg::PointCloud2 out;
  out.header = cloud.header;

  sensor_msgs::PointCloud2Modifier modifier(out);
  modifier.setPointCloud2FieldsByString(1, "xyz");
  modifier.resize(voxels.size());   // also sets height = 1, width = size
  out.is_dense = true;              // no NaNs left

  sensor_msgs::PointCloud2Iterator<float> out_x(out, "x");
  sensor_msgs::PointCloud2Iterator<float> out_y(out, "y");
  sensor_msgs::PointCloud2Iterator<float> out_z(out, "z");

  for (const auto & entry : voxels) {
    const VoxelSum & v = entry.second;
    *out_x = static_cast<float>(v.x / v.count);
    *out_y = static_cast<float>(v.y / v.count);
    *out_z = static_cast<float>(v.z / v.count);
    ++out_x;
    ++out_y;
    ++out_z;
  }

  return out;
}

}  // namespace perception
