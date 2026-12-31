// One turn of the 2D laser scanner. Same meaning as sensor_msgs/LaserScan.
#pragma once

#include <vector>

#include "robot_nav/geometry.hpp"

namespace robot_nav {

struct LaserScan {
  double angle_min = -kPi;
  double angle_increment = 0.0;
  double range_max = 0.0;
  // Metres. +infinity = nothing within range_max. NaN = the reading was lost.
  std::vector<double> ranges;

  double angle(std::size_t i) const { return angle_min + static_cast<double>(i) * angle_increment; }
};

// Only the beams that hit something, as points in the robot's frame.
inline std::vector<Point> hit_points(const LaserScan& scan) {
  std::vector<Point> points;
  points.reserve(scan.ranges.size());
  for (std::size_t i = 0; i < scan.ranges.size(); ++i) {
    const double r = scan.ranges[i];
    if (std::isfinite(r) && r < scan.range_max) {
      points.push_back({r * std::cos(scan.angle(i)), r * std::sin(scan.angle(i))});
    }
  }
  return points;
}

}  // namespace robot_nav
