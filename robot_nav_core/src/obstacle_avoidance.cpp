#include "robot_nav/obstacle_avoidance.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace robot_nav {

bool ObstacleAvoidance::is_safe(Velocity command, const std::vector<Point>& obstacles) const {
  constexpr double kStep = 0.1;  // seconds
  // Points further away than the robot can get do not matter.
  const double reach = std::abs(command.linear) * config_.look_ahead_time + config_.safe_radius;

  for (const Point& obstacle : obstacles) {
    double nearest = std::hypot(obstacle.x, obstacle.y);
    if (nearest > reach) continue;
    Pose pose;
    for (double t = kStep; t <= config_.look_ahead_time + 1e-9; t += kStep) {
      pose = integrate(pose, command, kStep);
      const double d = distance(position(pose), obstacle);
      // If the robot is already too close, moving away is still allowed.
      if (d < config_.safe_radius && d < nearest) return false;
      nearest = d;
    }
  }
  return true;
}

Velocity ObstacleAvoidance::make_safe(Velocity wanted, const std::vector<Point>& obstacles) const {
  if (is_safe(wanted, obstacles)) return wanted;

  // Try slower and more or less curved versions, and keep the one closest to what was wanted.
  Velocity best;
  double best_penalty = std::numeric_limits<double>::infinity();
  for (const double speed_factor : {1.0, 0.75, 0.5, 0.25}) {
    for (int i = -6; i <= 6; ++i) {
      const Velocity option{wanted.linear * speed_factor,
                            std::clamp(wanted.angular + i * config_.max_angular / 6.0,
                                       -config_.max_angular, config_.max_angular)};
      if (option.linear <= 0.0) continue;
      const double penalty = (1.0 - speed_factor) +
                             std::abs(option.angular - wanted.angular) / config_.max_angular;
      if (penalty < best_penalty && is_safe(option, obstacles)) {
        best_penalty = penalty;
        best = option;
      }
    }
  }
  if (best_penalty < std::numeric_limits<double>::infinity()) return best;

  // No way forward. Back off slowly if possible, otherwise turn on the spot, which is always
  // safe for a round robot.
  const Velocity reverse{-config_.reverse_speed, 0.0};
  if (is_safe(reverse, obstacles)) return reverse;
  return {0.0, wanted.angular >= 0.0 ? 0.5 : -0.5};
}

}  // namespace robot_nav
