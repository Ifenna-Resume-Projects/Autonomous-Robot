#include "navigation/is_obstacle_too_close.hpp"

#include <algorithm>
#include <chrono>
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

bool isTooClose(
  bool was_too_close, double range, double min_distance, double clear_distance)
{
  // max(): a clear_distance below min_distance would make no sense, so ignore it.
  const double limit =
    was_too_close ? std::max(min_distance, clear_distance) : min_distance;
  return range < limit;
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

  // First tick only: wait briefly for a scan (the LiDAR sends one every 0.1 s)
  // instead of reporting "clear" without having looked.
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(250);
  while (!scan_received_ && !waited_for_first_scan_ &&
    std::chrono::steady_clock::now() < deadline)
  {
    callback_group_executor_.spin_once(std::chrono::milliseconds(50));
  }
  waited_for_first_scan_ = true;

  double min_distance = 0.40;
  getInput("min_distance", min_distance);
  double clear_distance = 0.50;
  getInput("clear_distance", clear_distance);

  if (!scan_received_) {
    RCLCPP_WARN_THROTTLE(
      node_->get_logger(), *node_->get_clock(), 5000,
      "IsObstacleTooClose: no scan received yet, reporting clear");
    return BT::NodeStatus::FAILURE;
  }

  too_close_ = isTooClose(too_close_, min_range_, min_distance, clear_distance);
  if (too_close_) {
    RCLCPP_WARN_THROTTLE(
      node_->get_logger(), *node_->get_clock(), 1000,
      "IsObstacleTooClose: obstacle %.2f m ahead (trips below %.2f m, clears above %.2f m)",
      min_range_, min_distance, clear_distance);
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
