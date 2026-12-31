// Position estimation and mapping together (a very small SLAM).
//  1. Predict: move the last estimate by what the wheels report.
//  2. Correct: shift the pose until the laser scan fits the map drawn so far.
//  3. Map: add the scan to the map from the corrected pose.
#pragma once

#include <vector>

#include "robot_nav/distance_field.hpp"
#include "robot_nav/occupancy_grid.hpp"

namespace robot_nav {

struct ScanMatchConfig {
  double sigma = 0.08;              // metres; how far from a wall a point still counts as a fit
  double linear_step = 0.04;        // first search step, halved until min_linear_step
  double angular_step = 0.03;       // radians
  int halvings = 4;
  double prior_linear_sigma = 0.10;   // trust in the wheel prediction (metres)
  double prior_angular_sigma = 0.10;  // trust in the wheel prediction (radians)
};

// Finds the pose near `guess` at which `points` (robot frame) lie best on the mapped obstacles.
Pose match_scan(const Grid<double>& distance_field, const std::vector<Point>& points,
                const Pose& guess, const ScanMatchConfig& config);

struct SlamConfig {
  MappingConfig mapping;
  ScanMatchConfig matching;
  bool use_scan_matching = true;   // false = trust the wheels alone
  double map_every_distance = 0.10;  // add a scan to the map after moving this far (metres)
  double map_every_angle = 0.10;     // or turning this much (radians)
};

class Slam {
 public:
  // `start` is where the robot begins. It defines the map frame.
  Slam(GridShape shape, const Pose& start, SlamConfig config = {});

  // `odometry` is the pose according to the wheels alone. Returns the corrected pose.
  Pose update(const Pose& odometry, const LaserScan& scan);

  const Pose& pose() const { return pose_; }
  const OccupancyGrid& map() const { return map_; }

 private:
  SlamConfig config_;
  OccupancyGrid map_;
  Grid<double> distance_field_;
  Pose pose_;
  Pose last_odometry_;
  Pose last_mapped_pose_;
  int scans_mapped_ = 0;
  bool has_odometry_ = false;
};

}  // namespace robot_nav
