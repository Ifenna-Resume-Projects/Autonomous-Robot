#include "navigation/is_obstacle_too_close.hpp"

#include <algorithm>
#include <cmath>
#include <memory>
#include <utility>

namespace navigation
{

double minRangeInArc(const sensor_msgs::msg::LaserScan & scan, double half_angle)
{
  double closest = std::numeric_limits<double>::infinity();
  for (std::size_t i = 0; i < scan.ranges.size(); ++i) {
    // Beam i points at angle_min + i * angle_increment (radians, 0 = ahead).
    const double angle = scan.angle_min + static_cast<double>(i) * scan.angle_increment;
    if (std::abs(angle) > half_angle) {
      continue;
    }
    const double r = scan.ranges[i];
    if (!std::isfinite(r) || r < scan.range_min || r > scan.range_max) {
      continue;   // no return, or a reading the sensor itself marks invalid
    }
    closest = std::min(closest, r);
  }
  return closest;
}

IsObstacleTooClose::IsObstacleTooClose(
  const std::string & name, const BT::NodeConfiguration & config)
: BT::ConditionNode(name, config)
{
  node_ = config.blackboard->get<rclcpp::Node::SharedPtr>("node");

  std::string scan_topic = "/scan";
  getInput("scan_topic", scan_topic);
  getInput("arc_half_angle", arc_half_angle_);

  // false = do not add this group to the node's default executor; we spin it.
  callback_group_ = node_->create_callback_group(
    rclcpp::CallbackGroupType::MutuallyExclusive, false);
  callback_group_executor_.add_callback_group(callback_group_, node_->get_node_base_interface());

  rclcpp::SubscriptionOptions options;
  options.callback_group = callback_group_;
  scan_sub_ = node_->create_subscription<sensor_msgs::msg::LaserScan>(
    scan_topic, rclcpp::SensorDataQoS(),
    [this](sensor_msgs::msg::LaserScan::SharedPtr msg) {scanCallback(std::move(msg));},
    options);

  RCLCPP_INFO(
    node_->get_logger(), "IsObstacleTooClose: watching %s, arc +/-%.2f rad",
    scan_topic.c_str(), arc_half_angle_);
}

void IsObstacleTooClose::scanCallback(sensor_msgs::msg::LaserScan::SharedPtr msg)
{
  min_range_ = minRangeInArc(*msg, arc_half_angle_);
  scan_received_ = true;
}

BT::NodeStatus IsObstacleTooClose::tick()
{
  // Process any scans that arrived since the last tick.
  callback_group_executor_.spin_some();

  double min_distance = 0.40;
  getInput("min_distance", min_distance);

  if (!scan_received_) {
    RCLCPP_WARN_THROTTLE(
      node_->get_logger(), *node_->get_clock(), 5000,
      "IsObstacleTooClose: no scan received yet, reporting clear");
    return BT::NodeStatus::FAILURE;
  }

  if (min_range_ < min_distance) {
    RCLCPP_WARN_THROTTLE(
      node_->get_logger(), *node_->get_clock(), 1000,
      "IsObstacleTooClose: obstacle %.2f m ahead (< %.2f m)", min_range_, min_distance);
    return BT::NodeStatus::SUCCESS;
  }
  return BT::NodeStatus::FAILURE;
}

}  // namespace navigation

#include "behaviortree_cpp/bt_factory.h"
BT_REGISTER_NODES(factory)
{
  factory.registerNodeType<navigation::IsObstacleTooClose>("IsObstacleTooClose");
}
