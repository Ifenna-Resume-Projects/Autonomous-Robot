// Unit tests for the point cloud filter.
//  - filterCloud(): the pure filtering function, on hand-made clouds
//  - PointCloudFilterComponent: the ROS node end to end, with a static TF
#include <gtest/gtest.h>

#include <chrono>
#include <cmath>
#include <limits>
#include <memory>
#include <set>
#include <stdexcept>
#include <vector>

#include "geometry_msgs/msg/transform_stamped.hpp"
#include "perception/cloud_filter.hpp"
#include "perception/pointcloud_filter_component.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "sensor_msgs/point_cloud2_iterator.hpp"
#include "tf2/LinearMath/Quaternion.hpp"
#include "tf2/LinearMath/Transform.hpp"
#include "tf2_ros/static_transform_broadcaster.hpp"

using perception::filterCloud;
using perception::FilterParams;
using sensor_msgs::msg::PointCloud2;

namespace
{

struct Point
{
  float x;
  float y;
  float z;
};

PointCloud2 makeCloud(
  const std::vector<Point> & points,
  const std::string & frame = "base_footprint")
{
  PointCloud2 cloud;
  cloud.header.frame_id = frame;
  sensor_msgs::PointCloud2Modifier modifier(cloud);
  modifier.setPointCloud2FieldsByString(1, "xyz");
  modifier.resize(points.size());
  sensor_msgs::PointCloud2Iterator<float> x(cloud, "x");
  sensor_msgs::PointCloud2Iterator<float> y(cloud, "y");
  sensor_msgs::PointCloud2Iterator<float> z(cloud, "z");
  for (const auto & p : points) {
    *x = p.x;
    *y = p.y;
    *z = p.z;
    ++x;
    ++y;
    ++z;
  }
  return cloud;
}

std::vector<Point> readCloud(const PointCloud2 & cloud)
{
  std::vector<Point> out;
  sensor_msgs::PointCloud2ConstIterator<float> x(cloud, "x");
  sensor_msgs::PointCloud2ConstIterator<float> y(cloud, "y");
  sensor_msgs::PointCloud2ConstIterator<float> z(cloud, "z");
  for (; x != x.end(); ++x, ++y, ++z) {
    out.push_back({*x, *y, *z});
  }
  return out;
}

// Points spaced 0.2 m apart (5x the 4 cm voxel), so each one is its own voxel.
std::vector<Point> grid(float z, int count)
{
  std::vector<Point> points;
  for (int i = 0; i < count; ++i) {
    points.push_back({1.0f + 0.2f * static_cast<float>(i % 5),
        -0.4f + 0.2f * static_cast<float>(i / 5),
        z});
  }
  return points;
}

}  // namespace

// The scenario from the project plan: ground at z = 0.0, obstacles at 0.6 and
// a ceiling at 2.5. Only the obstacle points may survive.
TEST(FilterCloud, KeepsObstaclesDropsGroundAndCeiling)
{
  std::vector<Point> points;
  for (const auto & p : grid(0.0f, 20)) {
    points.push_back(p);
                                                             }   // ground
  for (const auto & p : grid(0.6f, 15)) {
    points.push_back(p);
                                                             }   // obstacle
  for (const auto & p : grid(2.5f, 10)) {
    points.push_back(p);
                                                             }   // ceiling

  const PointCloud2 out = filterCloud(makeCloud(points), FilterParams{});
  const auto kept = readCloud(out);

  ASSERT_EQ(kept.size(), 15u);
  for (const auto & p : kept) {
    EXPECT_GE(p.z, 0.05f);
    EXPECT_LE(p.z, 1.80f);
    EXPECT_NEAR(p.z, 0.6f, 1e-5f);
  }
}

TEST(FilterCloud, HeightLimitsAreInclusiveBoundaries)
{
  FilterParams params;
  params.min_z = 0.10;
  params.max_z = 1.00;
  const auto out = readCloud(filterCloud(makeCloud({
    {1.0f, 0.0f, 0.09f},     // just below min_z: dropped
    {1.4f, 0.0f, 0.11f},     // just above min_z: kept
    {1.8f, 0.0f, 0.99f},     // just below max_z: kept
    {2.2f, 0.0f, 1.01f},     // just above max_z: dropped
    }), params));
  EXPECT_EQ(out.size(), 2u);
}

TEST(FilterCloud, DropsPointsOutsideHorizontalRange)
{
  // Defaults: keep 0.25 m <= sqrt(x^2 + y^2) <= 4.0 m.
  const auto out = readCloud(filterCloud(makeCloud({
    {0.1f, 0.1f, 0.5f},      // r = 0.14: too close
    {3.0f, 0.0f, 0.5f},      // r = 3.00: kept
    {3.0f, 3.0f, 0.5f},      // r = 4.24: too far
    {0.0f, -2.0f, 0.5f},     // r = 2.00: kept (range ignores z and direction)
    }), FilterParams{}));
  ASSERT_EQ(out.size(), 2u);
  for (const auto & p : out) {
    const float r = std::hypot(p.x, p.y);
    EXPECT_GE(r, 0.25f);
    EXPECT_LE(r, 4.0f);
  }
}

TEST(FilterCloud, RemovesNanAndInfinitePoints)
{
  const float nan = std::numeric_limits<float>::quiet_NaN();
  const float inf = std::numeric_limits<float>::infinity();
  const PointCloud2 out = filterCloud(makeCloud({
    {nan, 0.0f, 0.5f},
    {1.0f, inf, 0.5f},
    {1.0f, 0.0f, -inf},
    {1.0f, 0.0f, 0.5f},      // the only valid point
    }), FilterParams{});
  EXPECT_EQ(out.width, 1u);
  EXPECT_TRUE(out.is_dense);
}

TEST(FilterCloud, MergesPointsInOneVoxelIntoTheirCentroid)
{
  // Four points inside the voxel x in [1.00, 1.04), y in [0.00, 0.04),
  // z in [0.48, 0.52): their average is (1.02, 0.02, 0.50).
  const auto out = readCloud(filterCloud(makeCloud({
    {1.01f, 0.01f, 0.49f}, {1.03f, 0.01f, 0.51f},
    {1.01f, 0.03f, 0.51f}, {1.03f, 0.03f, 0.49f},
    }), FilterParams{}));
  ASSERT_EQ(out.size(), 1u);
  EXPECT_NEAR(out[0].x, 1.02f, 1e-5f);
  EXPECT_NEAR(out[0].y, 0.02f, 1e-5f);
  EXPECT_NEAR(out[0].z, 0.50f, 1e-5f);
}

TEST(FilterCloud, NegativeCoordinatesUseFloorNotTruncation)
{
  // y = -0.01 and y = +0.01 straddle zero. floor() puts them in voxels -1 and
  // 0; truncating toward zero would wrongly merge them into one voxel.
  const auto out = readCloud(filterCloud(makeCloud({
    {1.01f, -0.01f, 0.5f},
    {1.01f, 0.01f, 0.5f},
    }), FilterParams{}));
  EXPECT_EQ(out.size(), 2u);
}

TEST(FilterCloud, OutputLayoutAndHeader)
{
  PointCloud2 in = makeCloud(grid(0.6f, 3), "some_frame");
  in.header.stamp.sec = 42;
  const PointCloud2 out = filterCloud(in, FilterParams{});
  EXPECT_EQ(out.header.frame_id, "some_frame");
  EXPECT_EQ(out.header.stamp.sec, 42);
  EXPECT_EQ(out.height, 1u);               // unorganised cloud
  EXPECT_EQ(out.width, 3u);
  ASSERT_EQ(out.fields.size(), 3u);        // x, y, z only
  // 3 x float32 = 12 bytes, padded to 16 by PointCloud2Modifier for alignment
  EXPECT_EQ(out.point_step, 16u);
  EXPECT_EQ(out.data.size(), 3u * out.point_step);
}

// The limits must apply AFTER the transform. Camera 1 m up, pitched 90 degrees
// down: a rotation of +90 degrees about y sends (x, y, z) to (z, y, -x), so a
// point d metres along the camera's x axis ends up at height 1 - d.
TEST(FilterCloud, AppliesTransformBeforeLimits)
{
  tf2::Quaternion q;
  q.setRPY(0.0, M_PI / 2.0, 0.0);
  const tf2::Transform to_target(q, tf2::Vector3(0.0, 0.0, 1.0));
  const auto out = readCloud(filterCloud(makeCloud({
    {1.0f, 0.0f, 2.0f},      // -> (2.0, 0.0, 0.0): on the floor, dropped
    {0.3f, 0.5f, 2.0f},      // -> (2.0, 0.5, 0.7): kept
    }), FilterParams{}, to_target));
  ASSERT_EQ(out.size(), 1u);
  EXPECT_NEAR(out[0].x, 2.0f, 1e-5f);
  EXPECT_NEAR(out[0].y, 0.5f, 1e-5f);
  EXPECT_NEAR(out[0].z, 0.7f, 1e-5f);
}

TEST(FilterCloud, EmptyCloudGivesEmptyCloud)
{
  const PointCloud2 out = filterCloud(makeCloud({}), FilterParams{});
  EXPECT_EQ(out.width, 0u);
  EXPECT_TRUE(out.data.empty());
}

TEST(FilterCloud, RejectsNonPositiveLeafSize)
{
  FilterParams params;
  params.voxel_leaf_size = 0.0;
  EXPECT_THROW(filterCloud(makeCloud(grid(0.6f, 1)), params), std::invalid_argument);
}

TEST(VoxelKey, NeighbouringIndicesGiveDistinctKeys)
{
  std::set<std::uint64_t> keys;
  for (int x = -2; x <= 2; ++x) {
    for (int y = -2; y <= 2; ++y) {
      for (int z = -2; z <= 2; ++z) {
        keys.insert(perception::voxelKey(x, y, z));
      }
    }
  }
  EXPECT_EQ(keys.size(), 125u);   // 5 x 5 x 5, no collisions
}

// End to end: start the real component, give it a static camera -> base
// transform, publish a camera-frame cloud and check what comes out.
class ComponentTest : public ::testing::Test
{
protected:
  static void SetUpTestSuite() {rclcpp::init(0, nullptr);}
  static void TearDownTestSuite() {rclcpp::shutdown();}
};

TEST_F(ComponentTest, TransformsIntoTargetFrameAndFilters)
{
  rclcpp::NodeOptions options;
  options.parameter_overrides({{"target_frame", "base_footprint"}});
  auto filter = std::make_shared<perception::PointCloudFilterComponent>(options);
  auto helper = std::make_shared<rclcpp::Node>("test_helper");

  // Camera 1.0 m above the floor, looking straight ahead (no rotation).
  tf2_ros::StaticTransformBroadcaster tf_broadcaster(helper);
  geometry_msgs::msg::TransformStamped tf;
  tf.header.frame_id = "base_footprint";
  tf.child_frame_id = "test_camera";
  tf.transform.translation.z = 1.0;
  tf.transform.rotation.w = 1.0;
  tf_broadcaster.sendTransform(tf);

  std::vector<PointCloud2::SharedPtr> received;
  auto sub = helper->create_subscription<PointCloud2>(
    "camera/obstacles_filtered", rclcpp::SensorDataQoS(),
    [&received](PointCloud2::SharedPtr msg) {received.push_back(msg);});
  auto pub = helper->create_publisher<PointCloud2>("camera/points", rclcpp::SensorDataQoS());

  // In the camera frame: z = -1.0 is the floor, z = -0.4 is 0.6 m above it.
  PointCloud2 cloud = makeCloud({
    {2.0f, 0.0f, -1.0f},      // floor            -> dropped
    {2.0f, 0.5f, -0.4f},      // obstacle at 0.6  -> kept
    {2.4f, -0.5f, -0.4f},     // obstacle at 0.6  -> kept
    }, "test_camera");

  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(filter);
  executor.add_node(helper);

  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(10);
  while (received.empty() && std::chrono::steady_clock::now() < deadline) {
    cloud.header.stamp = helper->now();
    pub->publish(cloud);
    executor.spin_some(std::chrono::milliseconds(100));
  }

  ASSERT_FALSE(received.empty()) << "no filtered cloud received within 10 s";
  const auto & out = *received.back();
  EXPECT_EQ(out.header.frame_id, "base_footprint");
  const auto points = readCloud(out);
  ASSERT_EQ(points.size(), 2u);
  for (const auto & p : points) {
    EXPECT_NEAR(p.z, 0.6f, 1e-4f);   // camera z -0.4 + 1.0 m offset
  }
}
