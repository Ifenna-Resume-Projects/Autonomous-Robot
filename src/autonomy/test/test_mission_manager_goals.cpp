// Runs the real MissionManagerNode against a fake navigate_to_pose server.
//
// Regression test: rclcpp_action calls the goal-response callback while holding
// an internal lock, so sending the next goal from inside it froze the node the
// first time Nav2 rejected a goal.
#include <gtest/gtest.h>

#include <atomic>
#include <chrono>
#include <memory>
#include <thread>
#include <vector>

#include "autonomy/mission_manager_node.hpp"
#include "nav2_msgs/action/navigate_to_pose.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"

using NavigateToPose = nav2_msgs::action::NavigateToPose;
using ServerGoalHandle = rclcpp_action::ServerGoalHandle<NavigateToPose>;

TEST(MissionManagerGoals, KeepsGoingAfterRejectedGoals)
{
  rclcpp::init(0, nullptr);

  // Like Nav2 while it starts: reject the first three goals, then complete the rest.
  auto server_node = std::make_shared<rclcpp::Node>("fake_nav2");
  std::atomic<int> rejected{0};
  std::atomic<int> accepted{0};
  auto server = rclcpp_action::create_server<NavigateToPose>(
    server_node, "navigate_to_pose",
    [&](const rclcpp_action::GoalUUID &, std::shared_ptr<const NavigateToPose::Goal>) {
      if (rejected < 3) {
        ++rejected;
        return rclcpp_action::GoalResponse::REJECT;
      }
      ++accepted;
      return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
    },
    [](const std::shared_ptr<ServerGoalHandle>) {
      return rclcpp_action::CancelResponse::ACCEPT;
    },
    [](const std::shared_ptr<ServerGoalHandle> handle) {
      handle->succeed(std::make_shared<NavigateToPose::Result>());
    });

  rclcpp::NodeOptions options;
  options.parameter_overrides({
    {"waypoints", std::vector<double>{1.0, 0.0, 0.0, 2.0, 0.0, 0.0}},
    {"max_retries", 0},
    {"retry_delay", 0.05},
    {"loop", false}});
  auto manager = std::make_shared<autonomy::MissionManagerNode>(options);

  // Each node gets its own thread, so a frozen manager cannot freeze the test.
  // The manager's thread is detached: if it deadlocks, it can never be joined.
  rclcpp::executors::SingleThreadedExecutor server_executor;
  server_executor.add_node(server_node);
  std::thread server_thread([&]() {server_executor.spin();});
  std::atomic<bool> manager_done{false};
  std::thread([manager, &manager_done]() {
      rclcpp::executors::SingleThreadedExecutor executor;
      executor.add_node(manager);
      executor.spin();
      executor.remove_node(manager);
      manager_done = true;
    }).detach();

  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(10);
  while (accepted < 2 && std::chrono::steady_clock::now() < deadline) {
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
  }
  EXPECT_EQ(rejected, 3);
  EXPECT_EQ(accepted, 2);   // no waypoint was lost, even with max_retries = 0

  rclcpp::shutdown();
  server_thread.join();
  const auto stop = std::chrono::steady_clock::now() + std::chrono::seconds(5);
  while (!manager_done && std::chrono::steady_clock::now() < stop) {
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
  }
  EXPECT_TRUE(manager_done) << "the patrol manager did not stop on shutdown";
}
