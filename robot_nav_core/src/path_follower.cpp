#include "robot_nav/path_follower.hpp"

#include <algorithm>
#include <cmath>

namespace robot_nav {

Point PathFollower::lookahead_point(Point robot, const std::vector<Point>& path) const {
  // 1. Find the point on the path that is closest to the robot.
  std::size_t segment = 0;
  Point closest = path.front();
  double closest_distance = distance(robot, closest);
  for (std::size_t i = 0; i + 1 < path.size(); ++i) {
    const Point a = path[i];
    const Point b = path[i + 1];
    const double dx = b.x - a.x;
    const double dy = b.y - a.y;
    const double length_squared = dx * dx + dy * dy;
    if (length_squared == 0.0) continue;
    const double t =
        std::clamp(((robot.x - a.x) * dx + (robot.y - a.y) * dy) / length_squared, 0.0, 1.0);
    const Point p{a.x + t * dx, a.y + t * dy};
    if (distance(robot, p) < closest_distance) {
      closest_distance = distance(robot, p);
      closest = p;
      segment = i;
    }
  }

  // 2. Walk along the path from there for the lookahead distance.
  double left = config_.lookahead;
  Point current = closest;
  for (std::size_t i = segment + 1; i < path.size(); ++i) {
    const double length = distance(current, path[i]);
    if (length >= left) {
      const double t = left / length;
      return {current.x + t * (path[i].x - current.x), current.y + t * (path[i].y - current.y)};
    }
    left -= length;
    current = path[i];
  }
  return path.back();
}

Velocity PathFollower::follow(const Pose& pose, const std::vector<Point>& path) const {
  if (path.empty()) return {};
  const Point target = lookahead_point(position(pose), path);
  const double target_distance = distance(position(pose), target);
  if (target_distance < 1e-6) return {};

  const double angle =
      normalize_angle(std::atan2(target.y - pose.y, target.x - pose.x) - pose.theta);
  if (std::abs(angle) > config_.turn_in_place) {
    return {0.0, std::copysign(config_.max_angular * 0.8, angle)};
  }

  // Slow down for sharp turns and near the end of the path.
  double speed = config_.max_linear * std::cos(angle);
  const double to_goal = distance(position(pose), path.back());
  speed *= std::clamp(to_goal / config_.slow_down_distance, 0.2, 1.0);

  // The arc that starts along the robot's heading and passes through the target.
  const double curvature = 2.0 * std::sin(angle) / target_distance;
  double turn_rate = speed * curvature;
  if (std::abs(turn_rate) > config_.max_angular) {
    speed *= config_.max_angular / std::abs(turn_rate);  // stay on the same arc, only slower
    turn_rate = std::copysign(config_.max_angular, turn_rate);
  }
  return {speed, turn_rate};
}

}  // namespace robot_nav
