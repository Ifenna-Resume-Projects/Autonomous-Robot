cmake_minimum_required(VERSION 3.12)
project(navigation)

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
find_package(sensor_msgs REQUIRED)
find_package(behaviortree_cpp REQUIRED)

# --- Custom Behavior Tree condition, loaded by bt_navigator at runtime ---
# bt_navigator opens lib<name>.so for each entry in plugin_lib_names and calls
# the BT_REGISTER_NODES function inside it, so this must be a SHARED library.
add_library(is_obstacle_too_close_bt_node SHARED
  src/is_obstacle_too_close.cpp
)

target_include_directories(is_obstacle_too_close_bt_node PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>
)

ament_target_dependencies(is_obstacle_too_close_bt_node
  rclcpp
  sensor_msgs
  behaviortree_cpp
)

# BT_PLUGIN_EXPORT makes BT_REGISTER_NODES define the exported
# BT_RegisterNodesFromPlugin() entry point that the BT factory looks up.
target_compile_definitions(is_obstacle_too_close_bt_node PRIVATE BT_PLUGIN_EXPORT)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()

  find_package(ament_cmake_ros REQUIRED)
  ament_add_ros_isolated_gtest(test_is_obstacle_too_close test/test_is_obstacle_too_close.cpp)
  target_link_libraries(test_is_obstacle_too_close is_obstacle_too_close_bt_node)
  # The plugin test loads the built .so the same way bt_navigator does.
  target_compile_definitions(test_is_obstacle_too_close PRIVATE
    BT_PLUGIN_PATH="$<TARGET_FILE:is_obstacle_too_close_bt_node>")
endif()

# --- Install rules ---
install(TARGETS is_obstacle_too_close_bt_node
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(DIRECTORY include/
  DESTINATION include/${PROJECT_NAME}
)

install(
  DIRECTORY launch config maps behavior_trees
  DESTINATION share/${PROJECT_NAME}
)

install(FILES bt_plugins.xml
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
