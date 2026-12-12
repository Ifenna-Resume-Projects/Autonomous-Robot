// Unit tests for the patrol manager's helpers: waypoint parsing and the
// yaw -> quaternion conversion used to build NavigateToPose goals.
#include <gtest/gtest.h>

#include <cmath>
#include <stdexcept>
#include <vector>

#include "autonomy/mission_manager_node.hpp"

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
