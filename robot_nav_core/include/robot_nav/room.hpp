// The true room: walls, boxes and pillars. Only the simulator may look at it.
#pragma once

#include <cstdint>
#include <vector>

#include "robot_nav/occupancy_grid.hpp"

namespace robot_nav {

struct Box {
  double min_x, min_y, max_x, max_y;
};
struct Pillar {
  Point center;
  double radius;
};

struct Room {
  std::vector<Box> boxes;  // walls are thin boxes
  std::vector<Pillar> pillars;
  Pose start;
  Point goal;

  // Distance from a point to the nearest surface; 0 inside an obstacle.
  double clearance(Point p) const;
  // Distance along a ray to the first surface, or +infinity if there is none.
  double ray_distance(Point from, double angle) const;
};

constexpr double kRoomSize = 10.0;       // metres, inside width and depth
constexpr double kPassableRadius = 0.35;  // every room has a route at least this wide each side

// The grid used for all maps: the room plus a small border.
GridShape room_grid();

// The room drawn as a perfect map (used to find the shortest path for the results).
OccupancyGrid true_map(const Room& room);

// Makes a random room. The same seed always gives the same room. Rooms with no route from
// start to goal are thrown away and redrawn.
Room random_room(std::uint64_t seed);

// Length of the shortest path that keeps the planner's minimum clearance, knowing the whole room.
double shortest_path_length(const Room& room, double clearance);

}  // namespace robot_nav
