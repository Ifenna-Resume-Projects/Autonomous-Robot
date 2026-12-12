#ifndef PERCEPTION__POINTCLOUD_FILTER_COMPONENT_HPP_
#define PERCEPTION__POINTCLOUD_FILTER_COMPONENT_HPP_

#include <memory>
#include <string>

#include "perception/cloud_filter.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "tf2_ros/buffer.hpp"
#include "tf2_ros/transform_listener.hpp"

namespace perception
{

// ROS wrapper around filterCloud(): subscribes to the raw depth-camera cloud,
// transforms it into a floor-level frame, filters it and republishes it for
// the Nav2 local costmap.
class PointCloudFilterComponent : public rclcpp::Node
{
public:
  explicit PointCloudFilterComponent(const rclcpp::NodeOptions & options);

private:
  void cloudCallback(sensor_msgs::msg::PointCloud2::ConstSharedPtr msg);

  std::string target_frame_;
  FilterParams params_;

  // The buffer stores recent transforms; the listener fills it from /tf.
  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;

  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_sub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_pub_;
};

}  // namespace perception

#endif  // PERCEPTION__POINTCLOUD_FILTER_COMPONENT_HPP_
