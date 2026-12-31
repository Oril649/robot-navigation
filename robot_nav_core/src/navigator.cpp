#include "robot_nav/navigator.hpp"

namespace robot_nav {

Navigator::Navigator(GridShape shape, const Pose& start, Point goal, NavigatorConfig config)
    : config_(config),
      slam_(shape, start, config.slam),
      planner_(config.planner),
      follower_(config.follower),
      avoidance_(config.avoidance),
      goal_(goal) {}

Velocity Navigator::step(const Pose& odometry, const LaserScan& scan) {
  const Pose pose = slam_.update(odometry, scan);

  if (at_goal_ || distance(position(pose), goal_) < config_.goal_tolerance) {
    at_goal_ = true;
    return {};
  }

  if (path_.empty() || ++steps_since_plan_ >= config_.replan_every_steps) {
    path_ = planner_.plan(slam_.map(), position(pose), goal_);
    steps_since_plan_ = 0;
  }
  if (path_.empty()) return {0.0, 0.5};  // no route: turn slowly and look around

  return avoidance_.make_safe(follower_.follow(pose, path_), hit_points(scan));
}

}  // namespace robot_nav
