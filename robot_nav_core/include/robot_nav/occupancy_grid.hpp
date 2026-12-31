// The map: for each cell, how likely it is that something stands there.
#pragma once

#include "robot_nav/grid.hpp"
#include "robot_nav/laser_scan.hpp"

namespace robot_nav {

enum class CellState { Unknown, Free, Occupied };

struct MappingConfig {
  double log_odds_hit = 0.85;    // added when a beam ends in the cell
  double log_odds_miss = -0.4;   // added when a beam passes through the cell
  double log_odds_limit = 4.0;   // clamp, so that old evidence can still be overruled
  double occupied_above = 0.8;   // log-odds needed to call a cell occupied
  double free_below = -0.3;      // log-odds needed to call a cell free
};

class OccupancyGrid {
 public:
  explicit OccupancyGrid(GridShape shape, MappingConfig config = {});

  // Adds one laser scan taken from `pose`.
  void add_scan(const Pose& pose, const LaserScan& scan);

  CellState state(Cell c) const;
  double probability(Cell c) const;  // 0 = free, 0.5 = unknown, 1 = occupied
  const GridShape& shape() const { return log_odds_.shape(); }

  // Rebuilds a map from known cell states (used for the true room and for ROS messages).
  void set_state(Cell c, CellState state);

 private:
  void add_evidence(Cell c, double amount);

  MappingConfig config_;
  Grid<double> log_odds_;
};

}  // namespace robot_nav
