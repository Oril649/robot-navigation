#include "robot_nav/distance_field.hpp"

#include <cmath>
#include <queue>

namespace robot_nav {

// A "brushfire": start a fire in every occupied cell and let it spread to the neighbours.
// Each cell remembers which occupied cell its fire came from, so the distance is a straight line
// and not a count of steps.
Grid<double> distance_to_obstacles(const OccupancyGrid& map, double max_distance) {
  const GridShape shape = map.shape();
  Grid<double> distances(shape, max_distance);
  Grid<int> source(shape, -1);
  std::queue<Cell> fire;

  for (int i = 0; i < shape.size(); ++i) {
    const Cell c = shape.cell_at(i);
    if (map.state(c) == CellState::Occupied) {
      distances.at(c) = 0.0;
      source.at(c) = i;
      fire.push(c);
    }
  }

  while (!fire.empty()) {
    const Cell c = fire.front();
    fire.pop();
    const Cell obstacle = shape.cell_at(source.at(c));
    for (int dy = -1; dy <= 1; ++dy) {
      for (int dx = -1; dx <= 1; ++dx) {
        const Cell next{c.x + dx, c.y + dy};
        if (!shape.contains(next)) continue;
        const double d = shape.resolution * std::hypot(next.x - obstacle.x, next.y - obstacle.y);
        if (d < distances.at(next)) {
          distances.at(next) = d;
          source.at(next) = source.at(c);
          fire.push(next);
        }
      }
    }
  }
  return distances;
}

}  // namespace robot_nav
