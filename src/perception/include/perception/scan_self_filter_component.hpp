#ifndef PERCEPTION__SCAN_SELF_FILTER_COMPONENT_HPP_
#define PERCEPTION__SCAN_SELF_FILTER_COMPONENT_HPP_

#include <memory>
#include <optional>
#include <string>

#include "perception/scan_self_filter.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "tf2_ros/buffer.hpp"
#include "tf2_ros/transform_listener.hpp"

namespace perception
{

// Subscribes to "scan_raw", removes the beams that hit the robot itself, and
// publishes the rest on "scan".
class ScanSelfFilterComponent : public rclcpp::Node
{
public:
  explicit ScanSelfFilterComponent(const rclcpp::NodeOptions & options);

private:
  void scanCallback(sensor_msgs::msg::LaserScan::UniquePtr msg);
  bool lookupLaserPose(const std::string & laser_frame);

  std::string base_frame_;
  RobotBox box_;
  std::optional<LaserPose> laser_pose_;   // empty until TF has the (fixed) mounting

  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  rclcpp::Publisher<sensor_msgs::msg::LaserScan>::SharedPtr scan_pub_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
};

}  // namespace perception

#endif  // PERCEPTION__SCAN_SELF_FILTER_COMPONENT_HPP_
