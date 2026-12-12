#include "perception/scan_self_filter.hpp"

#include <cmath>
#include <limits>

namespace perception
{

std::size_t maskSelfHits(
  sensor_msgs::msg::LaserScan & scan, const LaserPose & laser, const RobotBox & box)
{
  std::size_t masked = 0;
  for (std::size_t i = 0; i < scan.ranges.size(); ++i) {
    const double r = scan.ranges[i];
    if (!std::isfinite(r)) {
      continue;
    }
    // Beam i in the base frame: the laser's position plus r metres along the
    // beam's direction (polar to Cartesian: x = r cos(a), y = r sin(a)).
    const double angle =
      laser.yaw + scan.angle_min + static_cast<double>(i) * scan.angle_increment;
    const double x = laser.x + r * std::cos(angle);
    const double y = laser.y + r * std::sin(angle);

    if (x >= box.min_x && x <= box.max_x && y >= box.min_y && y <= box.max_y) {
      scan.ranges[i] = std::numeric_limits<float>::quiet_NaN();
      ++masked;
    }
  }
  return masked;
}

}  // namespace perception
