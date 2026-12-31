#include "robot_nav/room.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

#include "robot_nav/planner.hpp"
#include "robot_nav/random.hpp"

namespace robot_nav {
namespace {

constexpr double kInfinity = std::numeric_limits<double>::infinity();

double distance_to_box(Point p, const Box& box) {
  const double dx = std::max({box.min_x - p.x, 0.0, p.x - box.max_x});
  const double dy = std::max({box.min_y - p.y, 0.0, p.y - box.max_y});
  return std::hypot(dx, dy);
}

// Slab method: find when the ray is between the left and right side, and when it is between the
// bottom and top side. It is inside the box while both are true.
double ray_to_box(Point from, double dx, double dy, const Box& box) {
  double enter = 0.0;
  double leave = kInfinity;
  const auto clip = [&](double position, double direction, double low, double high) {
    if (std::abs(direction) < 1e-12) {
      if (position < low || position > high) leave = -kInfinity;  // parallel and outside
      return;
    }
    const double t1 = (low - position) / direction;
    const double t2 = (high - position) / direction;
    enter = std::max(enter, std::min(t1, t2));
    leave = std::min(leave, std::max(t1, t2));
  };
  clip(from.x, dx, box.min_x, box.max_x);
  clip(from.y, dy, box.min_y, box.max_y);
  return enter <= leave ? enter : kInfinity;
}

double ray_to_pillar(Point from, double dx, double dy, const Pillar& pillar) {
  const double to_x = pillar.center.x - from.x;
  const double to_y = pillar.center.y - from.y;
  const double along = to_x * dx + to_y * dy;  // distance to the point closest to the centre
  const double aside_squared = to_x * to_x + to_y * to_y - along * along;
  const double half_squared = pillar.radius * pillar.radius - aside_squared;
  if (along < 0.0 || half_squared < 0.0) return kInfinity;
  return std::max(0.0, along - std::sqrt(half_squared));
}

PlannerConfig shortest_path_config(double clearance) {
  PlannerConfig config;
  config.min_clearance = clearance;
  config.comfort_weight = 0.0;  // only length counts
  config.unknown_weight = 0.0;
  config.snap_distance = 0.1;
  return config;
}

// A wall across the room with one doorway.
void add_wall_with_door(Room& room, Random& random, bool vertical, double where) {
  const double door_width = random.uniform(1.0, 1.5);
  const double door_start = random.uniform(0.3, kRoomSize - 0.3 - door_width);
  const double door_end = door_start + door_width;
  const double low = where - 0.05;
  const double high = where + 0.05;
  if (vertical) {
    room.boxes.push_back({low, 0.0, high, door_start});
    room.boxes.push_back({low, door_end, high, kRoomSize});
  } else {
    room.boxes.push_back({0.0, low, door_start, high});
    room.boxes.push_back({door_end, low, kRoomSize, high});
  }
}

Room draw_room(Random& random) {
  Room room;
  const double s = kRoomSize;
  room.boxes = {{-0.2, -0.2, s + 0.2, 0.0},  // four outer walls
                {-0.2, s, s + 0.2, s + 0.2},
                {-0.2, 0.0, 0.0, s},
                {s, 0.0, s + 0.2, s}};

  const bool vertical = random.chance(0.5);
  if (random.chance(0.5)) {
    add_wall_with_door(room, random, vertical, random.uniform(3.5, 6.5));
  } else {
    add_wall_with_door(room, random, vertical, random.uniform(2.5, 4.0));
    add_wall_with_door(room, random, vertical, random.uniform(6.0, 7.5));
  }

  const int obstacles = random.integer(6, 14);
  for (int i = 0; i < obstacles; ++i) {
    const double x = random.uniform(0.5, s - 0.5);
    const double y = random.uniform(0.5, s - 0.5);
    if (random.chance(0.5)) {
      const double half_width = random.uniform(0.15, 0.6);
      const double half_depth = random.uniform(0.15, 0.6);
      room.boxes.push_back({x - half_width, y - half_depth, x + half_width, y + half_depth});
    } else {
      room.pillars.push_back({{x, y}, random.uniform(0.10, 0.45)});
    }
  }

  room.start.x = random.uniform(0.6, s - 0.6);
  room.start.y = random.uniform(0.6, s - 0.6);
  room.start.theta = random.uniform(-kPi, kPi);
  room.goal.x = random.uniform(0.6, s - 0.6);
  room.goal.y = random.uniform(0.6, s - 0.6);
  return room;
}

}  // namespace

double Room::clearance(Point p) const {
  double nearest = kInfinity;
  for (const Box& box : boxes) nearest = std::min(nearest, distance_to_box(p, box));
  for (const Pillar& pillar : pillars) {
    nearest = std::min(nearest, std::max(0.0, distance(p, pillar.center) - pillar.radius));
  }
  return nearest;
}

double Room::ray_distance(Point from, double angle) const {
  const double dx = std::cos(angle);
  const double dy = std::sin(angle);
  double nearest = kInfinity;
  for (const Box& box : boxes) nearest = std::min(nearest, ray_to_box(from, dx, dy, box));
  for (const Pillar& p : pillars) nearest = std::min(nearest, ray_to_pillar(from, dx, dy, p));
  return nearest;
}

GridShape room_grid() {
  constexpr double kBorder = 0.5;
  GridShape shape;
  shape.resolution = 0.05;
  shape.width = static_cast<int>(std::lround((kRoomSize + 2 * kBorder) / shape.resolution));
  shape.height = shape.width;
  shape.origin = {-kBorder, -kBorder};
  return shape;
}

OccupancyGrid true_map(const Room& room) {
  OccupancyGrid map(room_grid());
  for (int i = 0; i < map.shape().size(); ++i) {
    const Cell c = map.shape().cell_at(i);
    // A cell counts as occupied if an obstacle covers its centre.
    const bool occupied = room.clearance(map.shape().to_center(c)) <= 0.0;
    map.set_state(c, occupied ? CellState::Occupied : CellState::Free);
  }
  return map;
}

Room random_room(std::uint64_t seed) {
  Random random(seed);
  for (int attempt = 0; attempt < 10000; ++attempt) {
    const Room room = draw_room(random);
    const Point start = position(room.start);
    if (distance(start, room.goal) < 5.0) continue;
    if (room.clearance(start) < 0.45 || room.clearance(room.goal) < 0.45) continue;
    if (std::isfinite(shortest_path_length(room, kPassableRadius))) return room;
  }
  throw std::runtime_error("could not draw a passable room");
}

double shortest_path_length(const Room& room, double clearance) {
  const Planner planner(shortest_path_config(clearance));
  const std::vector<Point> path = planner.plan(true_map(room), position(room.start), room.goal);
  return path.empty() ? kInfinity : path_length(path);
}

}  // namespace robot_nav
