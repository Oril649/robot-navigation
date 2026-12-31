#include "robot_nav/planner.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <optional>
#include <queue>

namespace robot_nav {
namespace {

constexpr double kInfinity = std::numeric_limits<double>::infinity();

// How much one metre of driving through each cell costs. 1 = a comfortable free cell,
// more = near a wall or not seen yet, infinity = too close to an obstacle.
Grid<double> make_cost_map(const OccupancyGrid& map, const PlannerConfig& config) {
  const double reach = std::max(config.min_clearance, config.comfort_clearance);
  const Grid<double> distances = distance_to_obstacles(map, reach + map.shape().resolution);
  Grid<double> cost(map.shape(), 1.0);
  for (int i = 0; i < map.shape().size(); ++i) {
    const double d = distances.data()[i];
    double& value = cost.data()[i];
    if (d < config.min_clearance) {
      value = kInfinity;
      continue;
    }
    if (d < config.comfort_clearance) {
      value += config.comfort_weight * (config.comfort_clearance - d) /
               (config.comfort_clearance - config.min_clearance);
    }
    if (map.state(map.shape().cell_at(i)) == CellState::Unknown) value += config.unknown_weight;
  }
  return cost;
}

// The passable cell closest to `p`, if there is one within `max_distance`.
std::optional<Cell> nearest_passable(const Grid<double>& cost, Point p, double max_distance) {
  const GridShape& shape = cost.shape();
  const Cell center = shape.to_cell(p);
  if (shape.contains(center) && cost.at(center) != kInfinity) return center;

  const int reach = static_cast<int>(std::ceil(max_distance / shape.resolution));
  std::optional<Cell> best;
  double best_distance = max_distance;
  for (int y = center.y - reach; y <= center.y + reach; ++y) {
    for (int x = center.x - reach; x <= center.x + reach; ++x) {
      const Cell c{x, y};
      if (!shape.contains(c) || cost.at(c) == kInfinity) continue;
      const double d = distance(p, shape.to_center(c));
      if (d < best_distance) {
        best_distance = d;
        best = c;
      }
    }
  }
  return best;
}

// Shortest possible length between two cells when moving in 8 directions.
// It is never longer than the real path, which is what A* needs to find the best path.
double heuristic(Cell a, Cell b, double resolution) {
  const int dx = std::abs(a.x - b.x);
  const int dy = std::abs(a.y - b.y);
  return resolution * (std::max(dx, dy) + (std::sqrt(2.0) - 1.0) * std::min(dx, dy));
}

std::vector<Cell> a_star(const Grid<double>& cost, Cell start, Cell goal) {
  struct QueueItem {
    double estimated_total;  // cost so far + heuristic
    Cell cell;
    bool operator>(const QueueItem& other) const { return estimated_total > other.estimated_total; }
  };
  const GridShape& shape = cost.shape();
  Grid<double> cost_so_far(shape, kInfinity);
  Grid<int> came_from(shape, -1);
  Grid<char> finished(shape, 0);
  std::priority_queue<QueueItem, std::vector<QueueItem>, std::greater<>> open;

  cost_so_far.at(start) = 0.0;
  open.push({heuristic(start, goal, shape.resolution), start});

  while (!open.empty()) {
    const Cell c = open.top().cell;
    open.pop();
    if (finished.at(c)) continue;  // an older, worse entry for the same cell
    finished.at(c) = 1;
    if (c == goal) break;

    for (int dy = -1; dy <= 1; ++dy) {
      for (int dx = -1; dx <= 1; ++dx) {
        const Cell next{c.x + dx, c.y + dy};
        if ((dx == 0 && dy == 0) || !shape.contains(next) || cost.at(next) == kInfinity) continue;
        const double step = shape.resolution * std::hypot(dx, dy);
        const double total = cost_so_far.at(c) + step * 0.5 * (cost.at(c) + cost.at(next));
        if (total < cost_so_far.at(next)) {
          cost_so_far.at(next) = total;
          came_from.at(next) = shape.index(c);
          open.push({total + heuristic(next, goal, shape.resolution), next});
        }
      }
    }
  }

  if (!finished.at(goal)) return {};
  std::vector<Cell> path{goal};
  while (!(path.back() == start)) path.push_back(shape.cell_at(came_from.at(path.back())));
  std::reverse(path.begin(), path.end());
  return path;
}

// Cost of driving in a straight line. Samples the line every half cell.
double line_cost(const Grid<double>& cost, Point a, Point b) {
  const double length = distance(a, b);
  const int samples = std::max(1, static_cast<int>(std::ceil(2.0 * length / cost.shape().resolution)));
  double sum = 0.0;
  for (int i = 0; i < samples; ++i) {
    const double t = (i + 0.5) / samples;
    sum += cost.at(cost.shape().to_cell({a.x + t * (b.x - a.x), a.y + t * (b.y - a.y)}));
  }
  return sum / samples * length;
}

// A* on a grid can only turn in steps of 45 degrees, which makes zigzags. Replace a stretch by a
// straight line whenever the line is not more expensive than the stretch.
std::vector<Point> straighten(const Grid<double>& cost, const std::vector<Cell>& cells) {
  std::vector<Point> corners{cost.shape().to_center(cells.front())};
  std::size_t anchor = 0;
  while (anchor + 1 < cells.size()) {
    const Point from = cost.shape().to_center(cells[anchor]);
    std::size_t best = anchor + 1;
    double stretch = 0.0;
    for (std::size_t i = anchor + 1; i < cells.size(); ++i) {
      const Point to = cost.shape().to_center(cells[i]);
      stretch += line_cost(cost, cost.shape().to_center(cells[i - 1]), to);
      if (line_cost(cost, from, to) <= stretch * 1.001) best = i;
      else if (i > best + 20) break;  // one metre without success: stop looking
    }
    corners.push_back(cost.shape().to_center(cells[best]));
    anchor = best;
  }
  return corners;
}

}  // namespace

std::vector<Point> Planner::plan(const OccupancyGrid& map, Point start, Point goal) const {
  const Grid<double> cost = make_cost_map(map, config_);
  const auto start_cell = nearest_passable(cost, start, config_.snap_distance);
  const auto goal_cell = nearest_passable(cost, goal, config_.snap_distance);
  if (!start_cell || !goal_cell) return {};

  const std::vector<Cell> cells = a_star(cost, *start_cell, *goal_cell);
  if (cells.empty()) return {};
  std::vector<Point> path = straighten(cost, cells);

  // End exactly at the goal, not at the centre of its cell (unless the goal had to be moved).
  if (*goal_cell == map.shape().to_cell(goal)) path.back() = goal;
  return path;
}

}  // namespace robot_nav
