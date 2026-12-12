cmake_minimum_required(VERSION 3.12)
project(perception)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# Default to an optimised build. A debug build of the point cloud filter is
# about 9x slower (measured 1.6 Hz vs 14 Hz on a 640x480 cloud).
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# --- Dependencies ---
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)

# --- The component, built as a SHARED library so a container can load it ---
add_library(pointcloud_filter_component SHARED
  src/cloud_filter.cpp
  src/pointcloud_filter_component.cpp
)

target_include_directories(pointcloud_filter_component PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>
)

ament_target_dependencies(pointcloud_filter_component
  rclcpp
  rclcpp_components
  sensor_msgs
  geometry_msgs
  tf2
  tf2_ros
  tf2_geometry_msgs
)

# --- LaserScan self-filter: masks the beams that hit the robot's own wheels ---
add_library(scan_self_filter_component SHARED
  src/scan_self_filter.cpp
  src/scan_self_filter_component.cpp
)

target_include_directories(scan_self_filter_component PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>
)

ament_target_dependencies(scan_self_filter_component
  rclcpp
  rclcpp_components
  sensor_msgs
  tf2
  tf2_ros
  tf2_geometry_msgs
)

rclcpp_components_register_node(scan_self_filter_component
  PLUGIN "perception::ScanSelfFilterComponent"
  EXECUTABLE scan_self_filter_node
)

# Register the class so component containers can find it by name, and also
# generate a standalone executable (pointcloud_filter_node) for debugging.
rclcpp_components_register_node(pointcloud_filter_component
  PLUGIN "perception::PointCloudFilterComponent"
  EXECUTABLE pointcloud_filter_node
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()

  # Each ROS-using test runs on its own DDS domain (ament_cmake_ros), so it
  # cannot see or disturb a robot running on the same machine.
  find_package(ament_cmake_ros REQUIRED)
  ament_add_ros_isolated_gtest(test_pointcloud_filter test/test_pointcloud_filter.cpp)
  target_link_libraries(test_pointcloud_filter pointcloud_filter_component)

  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_scan_self_filter test/test_scan_self_filter.cpp)
  target_link_libraries(test_scan_self_filter scan_self_filter_component)
endif()

# --- Install rules (all before ament_package) ---
install(TARGETS pointcloud_filter_component scan_self_filter_component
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
