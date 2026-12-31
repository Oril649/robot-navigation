// For every cell: how far is the nearest occupied cell?
// The planner uses it to keep clear of walls, the scan matcher to compare a scan with the map.
#pragma once

#include "robot_nav/occupancy_grid.hpp"

namespace robot_nav {

// Distances are in metres, measured between cell centres, and capped at `max_distance`.
Grid<double> distance_to_obstacles(const OccupancyGrid& map, double max_distance);

}  // namespace robot_nav
