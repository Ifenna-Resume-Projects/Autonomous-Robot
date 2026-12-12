#include "autonomy/mission_manager_node.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <functional>
#include <stdexcept>
#include <utility>

#include "tf2/LinearMath/Quaternion.hpp"

namespace autonomy
{

using namespace std::chrono_literals;

std::vector<Waypoint> parseWaypoints(const std::vector<double> & flat)
{
  if (flat.empty() || flat.size() % 3 != 0) {
    throw std::invalid_argument(
            "waypoints must be a non-empty list of [x, y, yaw] triples, got " +
            std::to_string(flat.size()) + " numbers");
  }
  std::vector<Waypoint> out;
  out.reserve(flat.size() / 3);
  for (std::size_t i = 0; i < flat.size(); i += 3) {
    out.push_back({flat[i], flat[i + 1], flat[i + 2]});
  }
  return out;
}

geometry_msgs::msg::PoseStamped makePose(const Waypoint & wp, const std::string & frame_id)
{
  geometry_msgs::msg::PoseStamped pose;
  pose.header.frame_id = frame_id;
  pose.pose.position.x = wp.x;
  pose.pose.position.y = wp.y;

  // A rotation of yaw about z as a unit quaternion is
  // (x, y, z, w) = (0, 0, sin(yaw/2), cos(yaw/2)); setRPY does exactly this.
  tf2::Quaternion q;
  q.setRPY(0.0, 0.0, wp.yaw);
  pose.pose.orientation.x = q.x();
  pose.pose.orientation.y = q.y();
  pose.pose.orientation.z = q.z();
  pose.pose.orientation.w = q.w();
  return pose;
}

bool isOccupied(const nav_msgs::msg::OccupancyGrid & costmap, double x, double y, double radius)
{
  constexpr int kLethal = 100;
  const double res = costmap.info.resolution;
  if (res <= 0.0) {
    return false;   // empty message
  }
  const int width = static_cast<int>(costmap.info.width);
  const int height = static_cast<int>(costmap.info.height);

  // (x, y) in cell units, measured from the grid's corner.
  const double cx = (x - costmap.info.origin.position.x) / res;
  const double cy = (y - costmap.info.origin.position.y) / res;
  const double r = radius / res;

  // Look at the square of cells around the point, clipped to the grid, and keep
  // those whose centre (+0.5) is inside the circle.
  const int x0 = std::max(0, static_cast<int>(std::floor(cx - r)));
  const int x1 = std::min(width - 1, static_cast<int>(std::floor(cx + r)));
  const int y0 = std::max(0, static_cast<int>(std::floor(cy - r)));
  const int y1 = std::min(height - 1, static_cast<int>(std::floor(cy + r)));
  for (int iy = y0; iy <= y1; ++iy) {
    for (int ix = x0; ix <= x1; ++ix) {
      const double dx = ix + 0.5 - cx;
      const double dy = iy + 0.5 - cy;
      if (dx * dx + dy * dy > r * r) {
        continue;
      }
      // Cells are stored row by row, so cell (ix, iy) is at iy * width + ix.
      const auto i = static_cast<std::size_t>(iy) * static_cast<std::size_t>(width) +
        static_cast<std::size_t>(ix);
      if (costmap.data[i] >= kLethal) {
        return true;
      }
    }
  }
  return false;
}

MissionManagerNode::MissionManagerNode(const rclcpp::NodeOptions & options)
: rclcpp::Node("mission_manager", options)
{
  waypoints_ = parseWaypoints(declare_parameter<std::vector<double>>("waypoints"));
  frame_id_ = declare_parameter<std::string>("frame_id", "map");
  max_retries_ = declare_parameter<int>("max_retries", 2);
  retry_delay_ = declare_parameter<double>("retry_delay", 1.0);
  loop_ = declare_parameter<bool>("loop", true);
  max_loops_ = declare_parameter<int>("max_loops", 0);
  feedback_log_period_ = declare_parameter<double>("feedback_log_period", 2.0);

  occupied_radius_ = declare_parameter<double>("occupied_radius", 0.30);

  // Nav2 publishes the costmap as "transient local": late joiners still get
  // the last one, but only if they ask for it with the same setting.
  costmap_sub_ = create_subscription<nav_msgs::msg::OccupancyGrid>(
    "global_costmap/costmap", rclcpp::QoS(1).transient_local(),
    [this](nav_msgs::msg::OccupancyGrid::ConstSharedPtr msg) {costmap_ = std::move(msg);});

  client_ = rclcpp_action::create_client<NavigateToPose>(this, "navigate_to_pose");

  // Ctrl-C: rclcpp shuts the context down, after which nothing can be sent.
  // A pre-shutdown callback runs just before that, while a cancel request can
  // still go out, so the robot does not keep driving to its last goal.
  pre_shutdown_handle_ = get_node_base_interface()->get_context()->add_pre_shutdown_callback(
    [this]() {cancelActiveGoal();});

  RCLCPP_INFO(
    get_logger(), "Loaded %zu waypoints in '%s' (max_retries=%d, loop=%s, max_loops=%d)",
    waypoints_.size(), frame_id_.c_str(), max_retries_, loop_ ? "true" : "false", max_loops_);

  // Do not block the constructor (it may run inside a component container):
  // a timer checks whether Nav2's action server is up, then sends the goal.
  scheduleGoal(1s);
}

MissionManagerNode::~MissionManagerNode()
{
  get_node_base_interface()->get_context()->remove_pre_shutdown_callback(pre_shutdown_handle_);
}

void MissionManagerNode::scheduleGoal(std::chrono::nanoseconds delay)
{
  goal_timer_ = create_wall_timer(delay, [this]() {trySendGoal();});
}

std::chrono::nanoseconds MissionManagerNode::retryDelay() const
{
  return std::chrono::duration_cast<std::chrono::nanoseconds>(
    std::chrono::duration<double>(retry_delay_));
}

void MissionManagerNode::trySendGoal()
{
  goal_timer_->cancel();   // one shot
  if (finished_) {
    return;
  }
  if (!client_->action_server_is_ready()) {
    // Not started yet, or restarting: wait without using up any retries.
    RCLCPP_INFO_THROTTLE(
      get_logger(), *get_clock(), 10000, "Waiting for the navigate_to_pose action server...");
    scheduleGoal(1s);
    return;
  }
  sendCurrentGoal();
}

void MissionManagerNode::sendCurrentGoal()
{
  const Waypoint & wp = waypoints_[index_];
  NavigateToPose::Goal goal;
  goal.pose = makePose(wp, frame_id_);
  goal.pose.header.stamp = now();

  const std::string retry_note = retries_ > 0 ? " (retry " + std::to_string(retries_) + ")" : "";
  RCLCPP_INFO(
    get_logger(), "Waypoint %zu/%zu -> (%.2f, %.2f, yaw %.2f)%s", index_ + 1, waypoints_.size(),
    wp.x, wp.y, wp.yaw, retry_note.c_str());

  rclcpp_action::Client<NavigateToPose>::SendGoalOptions options;
  options.goal_response_callback =
    [this](const GoalHandle::SharedPtr & handle) {onGoalResponse(handle);};
  options.feedback_callback =
    [this](GoalHandle::SharedPtr handle,
    const std::shared_ptr<const NavigateToPose::Feedback> feedback) {
      onFeedback(std::move(handle), feedback);
    };
  options.result_callback =
    [this](const GoalHandle::WrappedResult & result) {onResult(result);};

  client_->async_send_goal(goal, options);
}

void MissionManagerNode::onGoalResponse(const GoalHandle::SharedPtr & handle)
{
  if (!handle) {
    // Nav2 refuses goals while it is starting up or inactive. That says nothing
    // about the waypoint, so try again later without using up a retry.
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), 10000,
      "Nav2 rejected the goal for waypoint %zu (is it active?), trying again every %.1f s",
      index_ + 1, retry_delay_);
    scheduleGoal(retryDelay());
    return;
  }
  active_goal_ = handle;
}

void MissionManagerNode::onFeedback(
  GoalHandle::SharedPtr /*handle*/,
  const std::shared_ptr<const NavigateToPose::Feedback> feedback)
{
  RCLCPP_INFO_THROTTLE(
    get_logger(), *get_clock(), static_cast<int64_t>(feedback_log_period_ * 1000.0),
    "Waypoint %zu: %.2f m to go, %d recoveries, %.1f s elapsed", index_ + 1,
    feedback->distance_remaining, feedback->number_of_recoveries,
    rclcpp::Duration(feedback->navigation_time).seconds());
}

void MissionManagerNode::onResult(const GoalHandle::WrappedResult & result)
{
  active_goal_.reset();
  if (finished_ || !rclcpp::ok()) {
    return;
  }

  switch (result.code) {
    case rclcpp_action::ResultCode::SUCCEEDED:
      RCLCPP_INFO(get_logger(), "Reached waypoint %zu", index_ + 1);
      ++succeeded_;
      advance();
      return;

    case rclcpp_action::ResultCode::ABORTED:
      // Checked only after a failed attempt: by then the robot has driven up to
      // the waypoint and its costmap is fresh. Checking before the first attempt
      // could skip a waypoint over an obstacle that has since moved away.
      if (currentWaypointOccupied()) {
        RCLCPP_ERROR(
          get_logger(), "Waypoint %zu has an obstacle on it, skipping it without more retries",
          index_ + 1);
        ++skipped_;
        advance();
      } else if (retries_ < max_retries_) {
        ++retries_;
        RCLCPP_WARN(
          get_logger(), "Waypoint %zu aborted, retrying (%d/%d)", index_ + 1, retries_,
          max_retries_);
        scheduleGoal(retryDelay());
      } else {
        RCLCPP_ERROR(
          get_logger(), "Waypoint %zu aborted %d times, skipping it", index_ + 1,
          retries_ + 1);
        ++skipped_;
        advance();
      }
      return;

    case rclcpp_action::ResultCode::CANCELED:
      // Someone else (RViz, the command line) cancelled our goal: stop rather
      // than fight them.
      RCLCPP_WARN(get_logger(), "Waypoint %zu was cancelled externally; patrol paused",
        index_ + 1);
      finished_ = true;
      return;

    default:
      RCLCPP_ERROR(get_logger(), "Unknown result code for waypoint %zu, skipping", index_ + 1);
      ++skipped_;
      advance();
      return;
  }
}

bool MissionManagerNode::currentWaypointOccupied() const
{
  if (occupied_radius_ <= 0.0 || !costmap_ || costmap_->header.frame_id != frame_id_) {
    return false;
  }
  const Waypoint & wp = waypoints_[index_];
  return isOccupied(*costmap_, wp.x, wp.y, occupied_radius_);
}

void MissionManagerNode::advance()
{
  retries_ = 0;
  ++index_;
  if (index_ < waypoints_.size()) {
    scheduleGoal(0s);
    return;
  }

  ++loops_done_;
  RCLCPP_INFO(
    get_logger(), "Patrol loop %d complete: %d reached, %d skipped", loops_done_, succeeded_,
    skipped_);

  if (loop_ && (max_loops_ == 0 || loops_done_ < max_loops_)) {
    index_ = 0;
    scheduleGoal(0s);
  } else {
    finished_ = true;
    RCLCPP_INFO(get_logger(), "Patrol finished");
  }
}

void MissionManagerNode::cancelActiveGoal()
{
  finished_ = true;
  if (client_ && active_goal_) {
    RCLCPP_INFO(get_logger(), "Shutting down: cancelling the active navigation goal");
    client_->async_cancel_all_goals();
  }
}

}  // namespace autonomy

#include "rclcpp_components/register_node_macro.hpp"
RCLCPP_COMPONENTS_REGISTER_NODE(autonomy::MissionManagerNode)
