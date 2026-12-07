# Notes from project setup

## Package Creation
Created the description, bringup, perception, navigation and autonomy packages with ros2 pkg create --build-type ament_cmake --license Apache-2.0 <package_name>

Fun fact: urdf = unified robot description format

## CMakeLists requirement in each package
Initially, the package creation set the minimum required cmake verison to 3.8. Upon looking at this further, I noticed that it could be benefical to use 3.12, so that I can set the cpp standard to 20.

This is beneficial because it ensures that the package is consistently built as c++ 20 on every machine, with no silent fallback to an older standard. This gives access to features that are present in c++20 but not in c++17. This is not a requirement, but it is nice to have

## Declaring core dependencies in package.xml
Below were added in each package.xml to include the dependencies that each package would need in the build, export and runtime stages

'''bash
  <depend>rclcpp</depend>
  <depend>rclcpp_components</depend>
  <depend>sensor_msgs</depend>
  <depend>geometry_msgs</depend>
  <depend>nav_msgs</depend>
  <depend>tf2</depend>
  <depend>tf2_ros</depend>
  '''

## Additional CMakeLists Requirements
When a package is built, I want to copy certain folders into its installed location. Ros2 tools such as `ros2 launch` look in the `install` folder, not the source folder, so files that are not installed can not be found there

'''cpp
install(DIRECTORY launch config
  DESTINATION share/${PROJECT_NAME}
)
'''