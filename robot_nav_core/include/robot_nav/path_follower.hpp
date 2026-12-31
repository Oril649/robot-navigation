// Pure pursuit: steer along an arc towards a point a little way ahead on the path.
#pragma once

#include <vector>

#include "robot_nav/geometry.hpp"

namespace robot_nav {

struct FollowerConfig {
  double lookahead = 0.45;        // metres
  double max_linear = 0.5;        // m/s
  double max_angular = 1.5;       // rad/s
  double turn_in_place = 0.9;     // rad; turn on the spot if the target is further aside than this
  double slow_down_distance = 0.6;  // metres before the goal
};

class PathFollower {
 public:
  explicit PathFollower(FollowerConfig config = {}) : config_(config) {}
  Velocity follow(const Pose& pose, const std::vector<Point>& path) const;

  // The point that the robot steers towards.
  Point lookahead_point(Point robot, const std::vector<Point>& path) const;

 private:
  FollowerConfig config_;
};

}  // namespace robot_nav
