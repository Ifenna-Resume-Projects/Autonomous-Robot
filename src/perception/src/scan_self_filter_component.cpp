#include "perception/scan_self_filter_component.hpp"

#include <stdexcept>
#include <utility>

#include "tf2/exceptions.hpp"
#include "tf2/utils.hpp"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

namespace perception
{

ScanSelfFilterComponent::ScanSelfFilterComponent(const rclcpp::NodeOptions & options)
: rclcpp::Node("scan_self_filter", options)
{
  base_frame_ = declare_parameter<std::string>("base_frame", "base_footprint");
  box_.min_x = declare_parameter<double>("min_x", -0.32);
  box_.max_x = declare_parameter<double>("max_x", 0.17);
  box_.min_y = declare_parameter<double>("min_y", -0.21);
  box_.max_y = declare_parameter<double>("max_y", 0.21);
  if (box_.min_x >= box_.max_x || box_.min_y >= box_.max_y) {
    throw std::invalid_argument("robot box: min must be smaller than max");
  }

  tf_buffer_ = std::make_unique<tf2_ros::Buffer>(get_clock());
  tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

  // Reliable output: RViz and other reliable subscribers would otherwise get
  // nothing; best-effort subscribers can still connect.
  scan_pub_ = create_publisher<sensor_msgs::msg::LaserScan>("scan", rclcpp::QoS(5));
  scan_sub_ = create_subscription<sensor_msgs::msg::LaserScan>(
    "scan_raw", rclcpp::SensorDataQoS(),
    [this](sensor_msgs::msg::LaserScan::UniquePtr msg) {scanCallback(std::move(msg));});
}

bool ScanSelfFilterComponent::lookupLaserPose(const std::string & laser_frame)
{
  try {
    // The laser is bolted on, so one lookup at any time (0 = latest) is enough.
    const auto tf = tf_buffer_->lookupTransform(base_frame_, laser_frame, tf2::TimePointZero);
    laser_pose_ = LaserPose{
      tf.transform.translation.x, tf.transform.translation.y,
      tf2::getYaw(tf.transform.rotation)};
    RCLCPP_INFO(
      get_logger(), "Laser at (%.3f, %.3f), yaw %.2f in '%s'", laser_pose_->x, laser_pose_->y,
      laser_pose_->yaw, base_frame_.c_str());
    return true;
  } catch (const tf2::TransformException & ex) {
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), 2000, "Waiting for the laser's mounting position: %s",
      ex.what());
    return false;
  }
}

void ScanSelfFilterComponent::scanCallback(sensor_msgs::msg::LaserScan::UniquePtr msg)
{
  // Without the mounting position self-hits cannot be recognised. Publish
  // nothing rather than phantom obstacles.
  if (!laser_pose_ && !lookupLaserPose(msg->header.frame_id)) {
    return;
  }
  maskSelfHits(*msg, *laser_pose_, box_);
  scan_pub_->publish(std::move(msg));
}

}  // namespace perception

#include "rclcpp_components/register_node_macro.hpp"
RCLCPP_COMPONENTS_REGISTER_NODE(perception::ScanSelfFilterComponent)
