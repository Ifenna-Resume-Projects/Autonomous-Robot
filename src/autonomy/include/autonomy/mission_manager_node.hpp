#ifndef AUTONOMY__MISSION_MANAGER_NODE_HPP_
#define AUTONOMY__MISSION_MANAGER_NODE_HPP_

#include <chrono>
#include <cstddef>
#include <memory>
#include <string>
#include <vector>

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "nav2_msgs/action/navigate_to_pose.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"

namespace autonomy
{

// One patrol stop: position in metres and heading (yaw) in radians.
struct Waypoint
{
  double x;
  double y;
  double yaw;
};

// Parse a flat [x1, y1, yaw1, x2, y2, yaw2, ...] list (ROS 2 parameters cannot
// hold a list of lists). Throws std::invalid_argument if the length is not a
// non-zero multiple of 3.
std::vector<Waypoint> parseWaypoints(const std::vector<double> & flat);

// Build a NavigateToPose goal pose: yaw is turned into a quaternion
// (rotation about the vertical axis only).
geometry_msgs::msg::PoseStamped makePose(const Waypoint & wp, const std::string & frame_id);

// True if the costmap has a lethal cell (value 100: an actual obstacle, not just
// the inflated area around one) within `radius` metres of (x, y). Cells outside
// the grid are ignored.
bool isOccupied(const nav_msgs::msg::OccupancyGrid & costmap, double x, double y, double radius);

// Patrol manager: sends NavigateToPose goals to Nav2's bt_navigator one at a
// time, retries a waypoint whose goal is ABORTED up to max_retries times,
// then skips it (straight away if the costmap shows an obstacle standing on
// it), and cancels the active goal when ROS shuts down.
class MissionManagerNode : public rclcpp::Node
{
public:
  using NavigateToPose = nav2_msgs::action::NavigateToPose;
  using GoalHandle = rclcpp_action::ClientGoalHandle<NavigateToPose>;

  explicit MissionManagerNode(const rclcpp::NodeOptions & options);
  ~MissionManagerNode() override;

private:
  // Send the current waypoint after `delay`. Action callbacks must use this and
  // never send a goal themselves: rclcpp_action holds a lock while it runs the
  // goal-response callback, and sending a goal needs the same lock.
  void scheduleGoal(std::chrono::nanoseconds delay);
  void trySendGoal();
  std::chrono::nanoseconds retryDelay() const;
  void sendCurrentGoal();
  void onGoalResponse(const GoalHandle::SharedPtr & handle);
  void onFeedback(
    GoalHandle::SharedPtr handle,
    const std::shared_ptr<const NavigateToPose::Feedback> feedback);
  void onResult(const GoalHandle::WrappedResult & result);
  void advance();       // move on to the next waypoint (or the next loop)
  void cancelActiveGoal();
  bool currentWaypointOccupied() const;

  // Parameters
  std::vector<Waypoint> waypoints_;
  std::string frame_id_;
  int max_retries_;
  double retry_delay_;                // seconds to wait before sending a goal again
  bool loop_;
  int max_loops_;                     // 0 = patrol forever when loop_ is true
  double feedback_log_period_;

  double occupied_radius_;            // 0 = never check the costmap

  // Progress
  std::size_t index_{0};
  int retries_{0};
  int loops_done_{0};
  bool finished_{false};
  int succeeded_{0};
  int skipped_{0};

  rclcpp_action::Client<NavigateToPose>::SharedPtr client_;
  GoalHandle::SharedPtr active_goal_;
  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr costmap_sub_;
  nav_msgs::msg::OccupancyGrid::ConstSharedPtr costmap_;
  rclcpp::TimerBase::SharedPtr goal_timer_;
  rclcpp::PreShutdownCallbackHandle pre_shutdown_handle_;
};

}  // namespace autonomy

#endif  // AUTONOMY__MISSION_MANAGER_NODE_HPP_
