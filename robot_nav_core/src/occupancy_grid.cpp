#include "robot_nav/occupancy_grid.hpp"

#include <algorithm>
#include <cmath>

namespace robot_nav {

OccupancyGrid::OccupancyGrid(GridShape shape, MappingConfig config)
    : config_(config), log_odds_(shape, 0.0) {}

void OccupancyGrid::add_evidence(Cell c, double amount) {
  double& value = log_odds_.at(c);
  value = std::clamp(value + amount, -config_.log_odds_limit, config_.log_odds_limit);
}

void OccupancyGrid::add_scan(const Pose& pose, const LaserScan& scan) {
  const Cell robot = shape().to_cell(position(pose));
  if (!shape().contains(robot)) return;

  // First find the cells that were hit. They must not be marked free by a neighbouring beam
  // that only grazes them, and no cell should count twice in one scan.
  Grid<char> seen(shape(), 0);  // 0 = not seen, 1 = passed through, 2 = hit
  for (std::size_t i = 0; i < scan.ranges.size(); ++i) {
    const double range = scan.ranges[i];
    if (std::isnan(range)) continue;  // lost beam: it tells us nothing

    const bool hit = range < scan.range_max;
    const double length = hit ? range : scan.range_max;
    const double angle = scan.angle(i);
    const Point end = transform(pose, {length * std::cos(angle), length * std::sin(angle)});

    const std::vector<Cell> line = cells_on_line(robot, shape().to_cell(end));
    for (std::size_t k = 0; k < line.size(); ++k) {
      if (!shape().contains(line[k])) break;
      const bool is_hit_cell = hit && k + 1 == line.size();
      char& mark = seen.at(line[k]);
      mark = std::max(mark, static_cast<char>(is_hit_cell ? 2 : 1));
    }
  }

  for (int i = 0; i < shape().size(); ++i) {
    if (seen.data()[i] == 1) add_evidence(shape().cell_at(i), config_.log_odds_miss);
    if (seen.data()[i] == 2) add_evidence(shape().cell_at(i), config_.log_odds_hit);
  }
}

CellState OccupancyGrid::state(Cell c) const {
  const double value = log_odds_.at(c);
  if (value > config_.occupied_above) return CellState::Occupied;
  if (value < config_.free_below) return CellState::Free;
  return CellState::Unknown;
}

double OccupancyGrid::probability(Cell c) const {
  return 1.0 / (1.0 + std::exp(-log_odds_.at(c)));
}

void OccupancyGrid::set_state(Cell c, CellState state) {
  double value = 0.0;
  if (state == CellState::Occupied) value = config_.log_odds_limit;
  if (state == CellState::Free) value = -config_.log_odds_limit;
  log_odds_.at(c) = value;
}

}  // namespace robot_nav
