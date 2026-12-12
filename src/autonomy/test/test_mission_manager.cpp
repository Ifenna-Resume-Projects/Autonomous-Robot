// Unit tests for the patrol manager's helpers: waypoint parsing and the
// yaw -> quaternion conversion used to build NavigateToPose goals.
#include <gtest/gtest.h>

#include <cmath>
#include <stdexcept>
#include <vector>

#include "autonomy/mission_manager_node.hpp"

using autonomy::isOccupied;
using autonomy::makePose;
using autonomy::parseWaypoints;
using autonomy::Waypoint;

TEST(ParseWaypoints, SplitsFlatListIntoTriples)
{
  const auto wps = parseWaypoints({1.0, 2.0, 0.5, -3.0, 4.0, -1.57});
  ASSERT_EQ(wps.size(), 2u);
  EXPECT_DOUBLE_EQ(wps[0].x, 1.0);
  EXPECT_DOUBLE_EQ(wps[0].y, 2.0);
  EXPECT_DOUBLE_EQ(wps[0].yaw, 0.5);
  EXPECT_DOUBLE_EQ(wps[1].x, -3.0);
  EXPECT_DOUBLE_EQ(wps[1].y, 4.0);
  EXPECT_DOUBLE_EQ(wps[1].yaw, -1.57);
}

TEST(ParseWaypoints, RejectsEmptyOrIncompleteLists)
{
  EXPECT_THROW(parseWaypoints({}), std::invalid_argument);
  EXPECT_THROW(parseWaypoints({1.0, 2.0}), std::invalid_argument);
  EXPECT_THROW(parseWaypoints({1.0, 2.0, 3.0, 4.0}), std::invalid_argument);
}

TEST(MakePose, CopiesPositionAndFrame)
{
  const auto pose = makePose(Waypoint{1.5, -2.5, 0.0}, "map");
  EXPECT_EQ(pose.header.frame_id, "map");
  EXPECT_DOUBLE_EQ(pose.pose.position.x, 1.5);
  EXPECT_DOUBLE_EQ(pose.pose.position.y, -2.5);
  EXPECT_DOUBLE_EQ(pose.pose.position.z, 0.0);
}

// A rotation of yaw about z is the quaternion (0, 0, sin(yaw/2), cos(yaw/2)).
TEST(MakePose, YawBecomesUnitQuaternionAboutZ)
{
  for (double yaw : {0.0, M_PI / 2.0, -M_PI / 2.0, M_PI, 0.3}) {
    const auto q = makePose(Waypoint{0.0, 0.0, yaw}, "map").pose.orientation;
    EXPECT_NEAR(q.x, 0.0, 1e-12) << "yaw " << yaw;
    EXPECT_NEAR(q.y, 0.0, 1e-12) << "yaw " << yaw;
    EXPECT_NEAR(q.z, std::sin(yaw / 2.0), 1e-12) << "yaw " << yaw;
    EXPECT_NEAR(q.w, std::cos(yaw / 2.0), 1e-12) << "yaw " << yaw;
    EXPECT_NEAR(q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w, 1.0, 1e-12);

    // Round trip: recover yaw with atan2(2(wz + xy), 1 - 2(y^2 + z^2)).
    const double back = std::atan2(2.0 * (q.w * q.z + q.x * q.y),
      1.0 - 2.0 * (q.y * q.y + q.z * q.z));
    EXPECT_NEAR(std::remainder(back - yaw, 2.0 * M_PI), 0.0, 1e-12) << "yaw " << yaw;
  }
}

// A 4 m x 4 m costmap (5 cm cells) whose corner is at (-2, -2), so world (0, 0)
// is in the middle, with one lethal cell at world (1.0, 0.5).
class IsOccupiedTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    grid_.info.resolution = 0.05f;
    grid_.info.width = 80;
    grid_.info.height = 80;
    grid_.info.origin.position.x = -2.0;
    grid_.info.origin.position.y = -2.0;
    grid_.data.assign(80 * 80, 0);
    grid_.data[50 * 80 + 60] = 100;   // column 60 -> x = 1.0, row 50 -> y = 0.5
  }
  nav_msgs::msg::OccupancyGrid grid_;
};

TEST_F(IsOccupiedTest, FindsLethalCellWithinRadiusOnly)
{
  EXPECT_TRUE(isOccupied(grid_, 1.0, 0.5, 0.30));
  EXPECT_TRUE(isOccupied(grid_, 0.8, 0.5, 0.30));
  EXPECT_FALSE(isOccupied(grid_, 0.6, 0.5, 0.30));
  EXPECT_FALSE(isOccupied(grid_, 0.5, 1.0, 0.30));   // x and y must not be swapped
}

TEST_F(IsOccupiedTest, IgnoresInflationAndUnknownCells)
{
  grid_.data.assign(80 * 80, 99);   // inflated, but not an obstacle itself
  EXPECT_FALSE(isOccupied(grid_, 0.0, 0.0, 0.30));
  grid_.data.assign(80 * 80, -1);   // unknown
  EXPECT_FALSE(isOccupied(grid_, 0.0, 0.0, 0.30));
}

TEST_F(IsOccupiedTest, HandlesPointsOffTheMapAndEmptyMaps)
{
  EXPECT_FALSE(isOccupied(grid_, 50.0, -50.0, 0.30));
  EXPECT_FALSE(isOccupied(nav_msgs::msg::OccupancyGrid{}, 0.0, 0.0, 0.30));
}
