// The last check before the motors. It looks only at the newest laser scan, not at the map,
// so it still works when the map or the estimated position is wrong.
#pragma once

#include <vector>

#include "robot_nav/geometry.hpp"

namespace robot_nav {

struct AvoidanceConfig {
  double safe_radius = 0.24;       // robot radius (0.20) plus a margin, metres
  double look_ahead_time = 1.2;    // seconds of motion to check
  double max_angular = 1.5;        // rad/s
  double reverse_speed = 0.1;      // m/s, used only when every way forward is blocked
};

class ObstacleAvoidance {
 public:
  explicit ObstacleAvoidance(AvoidanceConfig config = {}) : config_(config) {}

  // Returns the safe command closest to `wanted`. `obstacles` are in the robot's frame.
  Velocity make_safe(Velocity wanted, const std::vector<Point>& obstacles) const;

  // Would driving like this for look_ahead_time seconds stay clear of all obstacles?
  bool is_safe(Velocity command, const std::vector<Point>& obstacles) const;

 private:
  AvoidanceConfig config_;
};

}  // namespace robot_nav
