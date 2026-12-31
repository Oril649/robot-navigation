// Small geometry types shared by every part of the project.
#pragma once

#include <cmath>
#include <vector>

namespace robot_nav {

constexpr double kPi = 3.14159265358979323846;

struct Point {
  double x = 0.0;
  double y = 0.0;
};

// Position in metres and heading in radians (0 = along +x, positive = left turn).
struct Pose {
  double x = 0.0;
  double y = 0.0;
  double theta = 0.0;
};

// What the robot base is told to do: forward speed (m/s) and turn rate (rad/s).
struct Velocity {
  double linear = 0.0;
  double angular = 0.0;
};

inline double distance(Point a, Point b) { return std::hypot(a.x - b.x, a.y - b.y); }

inline Point position(const Pose& pose) { return {pose.x, pose.y}; }

// Wraps an angle to the range [-pi, pi].
inline double normalize_angle(double angle) { return std::remainder(angle, 2.0 * kPi); }

// Converts a point from the robot's frame to the frame in which `pose` is given.
inline Point transform(const Pose& pose, Point local) {
  const double c = std::cos(pose.theta);
  const double s = std::sin(pose.theta);
  return {pose.x + c * local.x - s * local.y, pose.y + s * local.x + c * local.y};
}

// Applies `motion`, given in the frame of `start`, on top of `start`.
inline Pose compose(const Pose& start, const Pose& motion) {
  const Point p = transform(start, {motion.x, motion.y});
  return {p.x, p.y, normalize_angle(start.theta + motion.theta)};
}

// The opposite of compose: the motion that leads from `from` to `to`.
inline Pose motion_between(const Pose& from, const Pose& to) {
  const double c = std::cos(from.theta);
  const double s = std::sin(from.theta);
  const double dx = to.x - from.x;
  const double dy = to.y - from.y;
  return {c * dx + s * dy, -s * dx + c * dy, normalize_angle(to.theta - from.theta)};
}

// Moves a pose for `dt` seconds at constant speed and turn rate (an arc).
inline Pose integrate(const Pose& pose, Velocity v, double dt) {
  const double middle = pose.theta + 0.5 * v.angular * dt;
  return {pose.x + v.linear * dt * std::cos(middle), pose.y + v.linear * dt * std::sin(middle),
          normalize_angle(pose.theta + v.angular * dt)};
}

inline double path_length(const std::vector<Point>& path) {
  double length = 0.0;
  for (std::size_t i = 1; i < path.size(); ++i) length += distance(path[i - 1], path[i]);
  return length;
}

}  // namespace robot_nav
