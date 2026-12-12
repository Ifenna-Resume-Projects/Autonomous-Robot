// Tests for the IsObstacleTooClose Behavior Tree condition.
//  - minRangeInArc(): the geometry, on hand-made scans
//  - the plugin .so loaded into a BehaviorTree.CPP factory exactly the way
//    bt_navigator loads it, then ticked against published scans
#include <gtest/gtest.h>

#include <chrono>
#include <cmath>
#include <limits>
#include <memory>
#include <string>
#include <thread>

#include "behaviortree_cpp/bt_factory.h"
#include "navigation/is_obstacle_too_close.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"

using navigation::isTooClose;
using navigation::minRangeInArc;
using sensor_msgs::msg::LaserScan;

namespace
{

// A 360-beam scan, one beam per degree from -180 to +179 degrees, all at
// `background` metres, with valid limits 0.30..12.0 m (like the robot's LiDAR).
LaserScan makeScan(float background)
{
  LaserScan scan;
  scan.header.frame_id = "laser_link";
  scan.angle_min = static_cast<float>(-M_PI);
  scan.angle_increment = static_cast<float>(M_PI / 180.0);
  scan.angle_max = scan.angle_min + 359.0f * scan.angle_increment;
  scan.range_min = 0.30f;
  scan.range_max = 12.0f;
  scan.ranges.assign(360, background);
  return scan;
}

// Index of the beam at `degrees` (0 = straight ahead).
std::size_t beam(int degrees) {return static_cast<std::size_t>(degrees + 180);}

constexpr double kThirtyDeg = 30.0 * M_PI / 180.0;

}  // namespace

TEST(MinRangeInArc, FindsClosestReadingInsideArc)
{
  LaserScan scan = makeScan(5.0f);
  scan.ranges[beam(10)] = 0.8f;
  scan.ranges[beam(-20)] = 0.6f;
  EXPECT_NEAR(minRangeInArc(scan, kThirtyDeg), 0.6, 1e-6);
}

TEST(MinRangeInArc, IgnoresReadingsOutsideArc)
{
  LaserScan scan = makeScan(5.0f);
  scan.ranges[beam(90)] = 0.4f;     // beside the robot
  scan.ranges[beam(180 - 1)] = 0.4f;  // behind it
  EXPECT_NEAR(minRangeInArc(scan, kThirtyDeg), 5.0, 1e-6);
}

TEST(MinRangeInArc, IgnoresInvalidReadings)
{
  LaserScan scan = makeScan(std::numeric_limits<float>::infinity());   // nothing seen
  scan.ranges[beam(0)] = 0.1f;                                         // below range_min
  scan.ranges[beam(5)] = 50.0f;                                        // above range_max
  scan.ranges[beam(-5)] = std::numeric_limits<float>::quiet_NaN();
  EXPECT_TRUE(std::isinf(minRangeInArc(scan, kThirtyDeg)));

  scan.ranges[beam(15)] = 2.0f;   // one valid reading
  EXPECT_NEAR(minRangeInArc(scan, kThirtyDeg), 2.0, 1e-6);
}

TEST(MinRangeInArc, ArcEdgeIsInclusive)
{
  LaserScan scan = makeScan(5.0f);
  scan.ranges[beam(30)] = 1.0f;     // exactly on the edge
  scan.ranges[beam(31)] = 0.5f;     // just outside
  // The beam angle is computed in float, so allow for rounding at the edge.
  EXPECT_NEAR(minRangeInArc(scan, kThirtyDeg + 1e-6), 1.0, 1e-6);
}

TEST(IsTooClose, TripsAtMinButClearsOnlyAboveClearDistance)
{
  EXPECT_FALSE(isTooClose(false, 0.45, 0.40, 0.50));   // not tripped yet
  EXPECT_TRUE(isTooClose(false, 0.39, 0.40, 0.50));    // trips
  EXPECT_TRUE(isTooClose(true, 0.45, 0.40, 0.50));     // same 0.45, stays tripped
  EXPECT_FALSE(isTooClose(true, 0.51, 0.40, 0.50));    // clears
}

TEST(IsTooClose, NothingInViewClearsAndBadClearDistanceIsIgnored)
{
  EXPECT_FALSE(isTooClose(true, std::numeric_limits<double>::infinity(), 0.40, 0.50));
  EXPECT_FALSE(isTooClose(true, 0.41, 0.40, 0.10));    // clear < min: use min
}

// ---- The plugin as bt_navigator uses it ----

class PluginTest : public ::testing::Test
{
protected:
  static void SetUpTestSuite() {rclcpp::init(0, nullptr);}
  static void TearDownTestSuite() {rclcpp::shutdown();}
};

TEST_F(PluginTest, LoadsFromSharedLibraryAndReactsToScans)
{
  // bt_navigator shares its node through the blackboard key "node".
  auto bt_node = std::make_shared<rclcpp::Node>("bt_test_node");
  auto blackboard = BT::Blackboard::create();
  blackboard->set<rclcpp::Node::SharedPtr>("node", bt_node);

  BT::BehaviorTreeFactory factory;
  factory.registerFromPlugin(BT_PLUGIN_PATH);   // the built .so, set in CMakeLists.txt

  const std::string xml =
    R"(
    <root BTCPP_format="4">
      <BehaviorTree ID="Main">
        <IsObstacleTooClose min_distance="0.40" scan_topic="/test_scan"/>
      </BehaviorTree>
    </root>)";
  BT::Tree tree = factory.createTreeFromText(xml, blackboard);

  // Before any scan arrives the condition must report "clear".
  EXPECT_EQ(tree.tickOnce(), BT::NodeStatus::FAILURE);

  auto publisher_node = std::make_shared<rclcpp::Node>("scan_publisher");
  auto pub = publisher_node->create_publisher<LaserScan>("/test_scan", rclcpp::SensorDataQoS());

  // Publish `scan` repeatedly and tick until the condition returns `want`.
  auto tick_until = [&](const LaserScan & scan, BT::NodeStatus want) {
      const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
      BT::NodeStatus status = BT::NodeStatus::IDLE;
      while (std::chrono::steady_clock::now() < deadline) {
        pub->publish(scan);
        std::this_thread::sleep_for(std::chrono::milliseconds(50));
        status = tree.tickOnce();
        if (status == want) {
          break;
        }
      }
      return status;
    };

  LaserScan blocked = makeScan(5.0f);
  blocked.ranges[beam(5)] = 0.35f;   // 0.35 m ahead: closer than 0.40
  EXPECT_EQ(tick_until(blocked, BT::NodeStatus::SUCCESS), BT::NodeStatus::SUCCESS);

  LaserScan between = makeScan(5.0f);
  between.ranges[beam(5)] = 0.45f;   // past 0.40 but not past 0.50: still tripped
  for (int i = 0; i < 5; ++i) {
    pub->publish(between);
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
    EXPECT_EQ(tree.tickOnce(), BT::NodeStatus::SUCCESS);
  }

  LaserScan clear = makeScan(5.0f);
  clear.ranges[beam(90)] = 0.35f;    // same distance but to the side: ignored
  EXPECT_EQ(tick_until(clear, BT::NodeStatus::FAILURE), BT::NodeStatus::FAILURE);
}
