#include "perception/pointcloud_filter_component.hpp"

#include <memory>
#include <stdexcept>
#include <utility>

#include "geometry_msgs/msg/transform_stamped.hpp"
#include "tf2/exceptions.hpp"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

namespace perception
{

PointCloudFilterComponent::PointCloudFilterComponent(const rclcpp::NodeOptions & options)
: rclcpp::Node("pointcloud_filter_component", options)
{
  // base_footprint sits on the floor (z = 0), so min_z/max_z are true
  // heights above the ground. base_link is 0.075 m up at axle height.
  target_frame_ = declare_parameter<std::string>("target_frame", "base_footprint");
  params_.min_z = declare_parameter<double>("min_z", 0.05);
  params_.max_z = declare_parameter<double>("max_z", 1.80);
  params_.min_range = declare_parameter<double>("min_range", 0.25);
  params_.max_range = declare_parameter<double>("max_range", 4.0);
  params_.voxel_leaf_size = declare_parameter<double>("voxel_leaf_size", 0.04);

  if (params_.voxel_leaf_size <= 0.0) {
    throw std::invalid_argument("voxel_leaf_size must be greater than 0");
  }

  // The buffer uses this node's clock, so it follows /clock when
  // use_sim_time is true. The listener fills it on a background thread.
  tf_buffer_ = std::make_unique<tf2_ros::Buffer>(get_clock());
  tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

  // SensorDataQoS = best effort, keep the newest few. Old frames are useless.
  cloud_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>(
    "camera/obstacles_filtered", rclcpp::SensorDataQoS());

  cloud_sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(
    "camera/points", rclcpp::SensorDataQoS(),
    [this](sensor_msgs::msg::PointCloud2::ConstSharedPtr msg) {cloudCallback(msg);});

  RCLCPP_INFO(
    get_logger(), "Filtering camera/points in frame '%s' (z %.2f..%.2f m, range %.2f..%.2f m, "
    "voxel %.3f m)", target_frame_.c_str(), params_.min_z, params_.max_z, params_.min_range,
    params_.max_range, params_.voxel_leaf_size);
}

void PointCloudFilterComponent::cloudCallback(sensor_msgs::msg::PointCloud2::ConstSharedPtr msg)
{
  // 1. Look up the transform from the cloud's own frame to the target frame,
  //    at the moment the cloud was captured.
  geometry_msgs::msg::TransformStamped transform;
  try {
    transform = tf_buffer_->lookupTransform(
      target_frame_, msg->header.frame_id, rclcpp::Time(msg->header.stamp),
      rclcpp::Duration::from_seconds(0.05));
  } catch (const tf2::TransformException & ex) {
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), 2000, "Cannot transform %s -> %s: %s",
      msg->header.frame_id.c_str(), target_frame_.c_str(), ex.what());
    return;
  }

  // 2. Transform, filter and voxel-downsample in one pass. (Transforming the
  //    whole cloud first would copy ~10 MB per frame to keep ~0.2% of it.)
  tf2::Transform to_target;
  tf2::fromMsg(transform.transform, to_target);
  auto out = std::make_unique<sensor_msgs::msg::PointCloud2>(
    filterCloud(*msg, params_, to_target));

  // 3. Publish by handing over ownership, so no copy is needed here either.
  out->header.stamp = msg->header.stamp;
  out->header.frame_id = target_frame_;
  cloud_pub_->publish(std::move(out));
}

}  // namespace perception

#include "rclcpp_components/register_node_macro.hpp"
RCLCPP_COMPONENTS_REGISTER_NODE(perception::PointCloudFilterComponent)
