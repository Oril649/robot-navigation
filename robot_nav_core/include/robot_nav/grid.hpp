// A 2D grid of values laid over the floor, with conversions between metres and cells.
#pragma once

#include <cmath>
#include <vector>

#include "robot_nav/geometry.hpp"

namespace robot_nav {

struct Cell {
  int x = 0;
  int y = 0;
  bool operator==(const Cell& other) const { return x == other.x && y == other.y; }
};

// Size and position of a grid. `origin` is the outer corner of cell (0, 0).
struct GridShape {
  int width = 0;
  int height = 0;
  double resolution = 0.05;  // metres per cell
  Point origin;

  bool contains(Cell c) const { return c.x >= 0 && c.y >= 0 && c.x < width && c.y < height; }
  int index(Cell c) const { return c.y * width + c.x; }
  Cell cell_at(int index) const { return {index % width, index / width}; }
  int size() const { return width * height; }

  Cell to_cell(Point p) const {
    return {static_cast<int>(std::floor((p.x - origin.x) / resolution)),
            static_cast<int>(std::floor((p.y - origin.y) / resolution))};
  }
  Point to_center(Cell c) const {
    return {origin.x + (c.x + 0.5) * resolution, origin.y + (c.y + 0.5) * resolution};
  }
};

template <typename T>
class Grid {
 public:
  Grid() = default;
  Grid(GridShape shape, T value) : shape_(shape), data_(shape.size(), value) {}

  const GridShape& shape() const { return shape_; }
  T& at(Cell c) { return data_[shape_.index(c)]; }
  const T& at(Cell c) const { return data_[shape_.index(c)]; }
  std::vector<T>& data() { return data_; }
  const std::vector<T>& data() const { return data_; }

 private:
  GridShape shape_;
  std::vector<T> data_;
};

// All cells crossed by a straight line, from `from` to `to` (Bresenham's algorithm).
std::vector<Cell> cells_on_line(Cell from, Cell to);

}  // namespace robot_nav
