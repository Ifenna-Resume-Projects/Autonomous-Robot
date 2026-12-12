// Unit tests for maskSelfHits(): readings on the robot itself become NaN,
// everything else is left alone.
#include <gtest/gtest.h>

#include <cmath>
#include <limits>

#include "perception/scan_self_filter.hpp"

using perception::LaserPose;
using perception::maskSelfHits;
using perception::RobotBox;
using sensor_msgs::msg::LaserScan;

namespace
{

// Robot body and laser mounting, as on the real model.
constexpr RobotBox kBox{-0.32, 0.17, -0.21, 0.21};
constexpr LaserPose kLaser{0.135, 0.0, 0.0};

// One beam per degree from -180 to +179, all at `range` metres.
LaserScan makeScan(float range)
{
  LaserScan scan;
  scan.angle_min = static_cast<float>(-M_PI);
  scan.angle_increment = static_cast<float>(M_PI / 180.0);
  scan.range_min = 0.12f;
  scan.range_max = 12.0f;
  scan.ranges.assign(360, range);
  return scan;
}

std::size_t beam(int degrees) {return static_cast<std::size_t>(degrees + 180);}

}  // namespace

TEST(MaskSelfHits, MasksWheelButKeepsObstacleAtTheSameRangeInFront)
{
  LaserScan scan = makeScan(5.0f);
  scan.ranges[beam(120)] = 0.20f;   // (0.035, 0.173): the left wheel
  scan.ranges[beam(-120)] = 0.20f;  // the right wheel
  scan.ranges[beam(0)] = 0.20f;     // (0.335, 0): something 0.165 m off the bumper

  EXPECT_EQ(maskSelfHits(scan, kLaser, kBox), 2u);
  EXPECT_TRUE(std::isnan(scan.ranges[beam(120)]));
  EXPECT_TRUE(std::isnan(scan.ranges[beam(-120)]));
  EXPECT_FLOAT_EQ(scan.ranges[beam(0)], 0.20f);
  EXPECT_FLOAT_EQ(scan.ranges[beam(90)], 5.0f);
}

TEST(MaskSelfHits, KeepsObstacleJustBesideTheWheel)
{
  LaserScan scan = makeScan(5.0f);
  scan.ranges[beam(90)] = 0.23f;    // y = 0.23: 2 cm outside the box
  EXPECT_EQ(maskSelfHits(scan, kLaser, kBox), 0u);
  EXPECT_FLOAT_EQ(scan.ranges[beam(90)], 0.23f);
}

TEST(MaskSelfHits, LeavesInfinityAlone)
{
  LaserScan scan = makeScan(std::numeric_limits<float>::infinity());
  EXPECT_EQ(maskSelfHits(scan, kLaser, kBox), 0u);
  EXPECT_TRUE(std::isinf(scan.ranges[beam(120)]));
}

TEST(MaskSelfHits, UsesTheLaserHeading)
{
  // Laser mounted backwards (yaw = 180 degrees): its 0-degree beam now points
  // at the robot's own body, and its 180-degree beam points forward.
  LaserScan scan = makeScan(0.20f);
  maskSelfHits(scan, LaserPose{0.135, 0.0, M_PI}, kBox);
  EXPECT_TRUE(std::isnan(scan.ranges[beam(0)]));
  EXPECT_FLOAT_EQ(scan.ranges[beam(-180)], 0.20f);
}
