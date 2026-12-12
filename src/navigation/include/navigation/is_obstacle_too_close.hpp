#ifndef NAVIGATION__IS_OBSTACLE_TOO_CLOSE_HPP_
#define NAVIGATION__IS_OBSTACLE_TOO_CLOSE_HPP_

#include <limits>
#include <string>

#include "behaviortree_cpp/condition_node.h"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"

namespace navigation
{

// Smallest valid range in the forward arc [-half_angle, +half_angle] of a
// scan (angle 0 = straight ahead of the laser). Readings that are NaN/inf or
// outside [range_min, range_max] are ignored. Returns +infinity when the arc
// has no valid reading.
double minRangeInArc(const sensor_msgs::msg::LaserScan & scan, double half_angle);

// Hysteresis, like a thermostat: once tripped (closer than min_distance) stay
// tripped until the obstacle is further than clear_distance. With a single
// threshold, sensor noise around it would flip the answer on every scan.
bool isTooClose(
  bool was_too_close, double range, double min_distance, double clear_distance);

// Behavior Tree condition for Nav2's bt_navigator.
//   SUCCESS  an obstacle came closer than min_distance in the forward arc and
//            is not yet further than clear_distance
//   FAILURE  the arc is clear, or no scan has arrived yet
//
// XML: <IsObstacleTooClose min_distance="0.40" clear_distance="0.50" scan_topic="/scan" arc_half_angle="0.52"/>
class IsObstacleTooClose : public BT::ConditionNode
{
public:
  IsObstacleTooClose(const std::string & name, const BT::NodeConfiguration & config);
  IsObstacleTooClose() = delete;

  BT::NodeStatus tick() override;

  static BT::PortsList providedPorts()
  {
    return {
      BT::InputPort<double>("min_distance", 0.40,
        "Obstacle distance from the laser (m) that counts as too close"),
      BT::InputPort<double>("clear_distance", 0.50,
        "Once tripped, distance (m) the obstacle must exceed to count as clear again"),
      BT::InputPort<std::string>("scan_topic", "/scan", "LaserScan topic"),
      BT::InputPort<double>("arc_half_angle", 0.52,
        "Half-width of the forward arc to check (rad); 0.52 = +/-30 degrees"),
    };
  }

private:
  void scanCallback(sensor_msgs::msg::LaserScan::SharedPtr msg);

  // bt_navigator's node, shared through the blackboard. The subscription
  // lives in its own callback group, spun from tick(), so this plugin does
  // not depend on (or interfere with) how bt_navigator spins its node.
  rclcpp::Node::SharedPtr node_;
  rclcpp::CallbackGroup::SharedPtr callback_group_;
  rclcpp::executors::SingleThreadedExecutor callback_group_executor_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;

  double arc_half_angle_{0.52};
  double min_range_{std::numeric_limits<double>::infinity()};
  bool scan_received_{false};
  bool waited_for_first_scan_{false};
  bool too_close_{false};
};

}  // namespace navigation

#endif  // NAVIGATION__IS_OBSTACLE_TOO_CLOSE_HPP_
