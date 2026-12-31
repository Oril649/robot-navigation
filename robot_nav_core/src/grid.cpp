#include "robot_nav/grid.hpp"

#include <cstdlib>

namespace robot_nav {

std::vector<Cell> cells_on_line(Cell from, Cell to) {
  const int dx = std::abs(to.x - from.x);
  const int dy = std::abs(to.y - from.y);
  const int step_x = from.x < to.x ? 1 : -1;
  const int step_y = from.y < to.y ? 1 : -1;

  std::vector<Cell> cells;
  Cell c = from;
  int error = dx - dy;  // > 0 means x is behind the true line, < 0 means y is behind
  while (true) {
    cells.push_back(c);
    if (c == to) return cells;
    const int doubled = 2 * error;
    if (doubled > -dy) {
      error -= dy;
      c.x += step_x;
    }
    if (doubled < dx) {
      error += dx;
      c.y += step_y;
    }
  }
}

}  // namespace robot_nav
