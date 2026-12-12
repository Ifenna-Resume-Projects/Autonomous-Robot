#ifndef PERCEPTION__SCAN_SELF_FILTER_HPP_
#define PERCEPTION__SCAN_SELF_FILTER_HPP_

#include <cstddef>

#include "sensor_msgs/msg/laser_scan.hpp"

namespace perception
{

// The robot seen from above, as a rectangle in the base frame (metres).
struct RobotBox
{
  double min_x;
  double max_x;
  double min_y;
  double max_y;
};

// Where the laser sits in the base frame: position (m) and heading (rad).
struct LaserPose
{
  double x;
  double y;
  double yaw;
};

// Replace every reading that lands inside the robot's own rectangle with NaN
// ("no valid measurement", REP 117). NaN, not infinity: infinity means "I
// looked and saw nothing", which would let a costmap clear the space behind
// the wheels that the beam never reached.
// Returns how many readings were masked.
std::size_t maskSelfHits(
  sensor_msgs::msg::LaserScan & scan, const LaserPose & laser, const RobotBox & box);

}  // namespace perception

#endif  // PERCEPTION__SCAN_SELF_FILTER_HPP_
