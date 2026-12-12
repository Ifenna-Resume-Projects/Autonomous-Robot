cmake_minimum_required(VERSION 3.12)
project(autonomy)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# --- Dependencies ---
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(nav2_msgs REQUIRED)
find_package(tf2 REQUIRED)

# --- Patrol manager: a composable node, also run as a standalone executable ---
add_library(mission_manager_component SHARED
  src/mission_manager_node.cpp
)

target_include_directories(mission_manager_component PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>
)

ament_target_dependencies(mission_manager_component
  rclcpp
  rclcpp_action
  rclcpp_components
  geometry_msgs
  nav_msgs
  nav2_msgs
  tf2
)

rclcpp_components_register_node(mission_manager_component
  PLUGIN "autonomy::MissionManagerNode"
  EXECUTABLE mission_manager_node
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()

  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_mission_manager test/test_mission_manager.cpp)
  target_link_libraries(test_mission_manager mission_manager_component)

  # Uses ROS topics, so it runs on its own DDS domain (ament_cmake_ros).
  find_package(ament_cmake_ros REQUIRED)
  ament_add_ros_isolated_gtest(test_mission_manager_goals test/test_mission_manager_goals.cpp)
  target_link_libraries(test_mission_manager_goals mission_manager_component)

  # Integration test: Nav2 (navigation package) must reach "active".
  find_package(launch_testing_ament_cmake REQUIRED)
  add_launch_test(test/test_navigation_lifecycle.py TIMEOUT 180)
endif()

# --- Install rules ---
install(TARGETS mission_manager_component
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(DIRECTORY include/
  DESTINATION include/${PROJECT_NAME}
)

install(DIRECTORY launch config
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
