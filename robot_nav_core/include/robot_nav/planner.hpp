// A* path planning on the occupancy grid.
#pragma once

#include <vector>

#include "robot_nav/distance_field.hpp"
#include "robot_nav/occupancy_grid.hpp"

namespace robot_nav {

struct PlannerConfig {
  double min_clearance = 0.27;       // never plan closer than this to an obstacle (metres)
  double comfort_clearance = 0.50;   // closer than this is allowed but costs extra
  double comfort_weight = 3.0;       // how strongly to prefer the comfortable distance
  double unknown_weight = 0.3;       // extra cost of crossing unknown cells
  double snap_distance = 0.5;        // how far a blocked start or goal may be moved
};

class Planner {
 public:
  explicit Planner(PlannerConfig config = {}) : config_(config) {}

  // Returns points from start to goal, or an empty path if there is no way.
  // Unknown cells count as passable: the robot plans optimistically and replans as it sees more.
  std::vector<Point> plan(const OccupancyGrid& map, Point start, Point goal) const;

 private:
  PlannerConfig config_;
};

}  // namespace robot_nav
