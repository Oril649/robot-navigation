// Puts the parts together: estimate position -> update map -> plan -> follow -> avoid.
// The ROS 2 nodes do the same with one node per part. This class is for tests and benchmarks.
#pragma once

#include <vector>

#include "robot_nav/obstacle_avoidance.hpp"
#include "robot_nav/path_follower.hpp"
#include "robot_nav/planner.hpp"
#include "robot_nav/slam.hpp"

namespace robot_nav {

struct NavigatorConfig {
  SlamConfig slam;
  PlannerConfig planner;
  FollowerConfig follower;
  AvoidanceConfig avoidance;
  double goal_tolerance = 0.15;   // metres, measured with the estimated position
  int replan_every_steps = 10;    // one second at 10 Hz
};

class Navigator {
 public:
  Navigator(GridShape shape, const Pose& start, Point goal, NavigatorConfig config = {});

  // One control step, called for each new laser scan.
  Velocity step(const Pose& odometry, const LaserScan& scan);

  bool at_goal() const { return at_goal_; }
  const Pose& pose() const { return slam_.pose(); }
  const OccupancyGrid& map() const { return slam_.map(); }
  const std::vector<Point>& path() const { return path_; }

 private:
  NavigatorConfig config_;
  Slam slam_;
  Planner planner_;
  PathFollower follower_;
  ObstacleAvoidance avoidance_;
  Point goal_;
  std::vector<Point> path_;
  int steps_since_plan_ = 0;
  bool at_goal_ = false;
};

}  // namespace robot_nav
