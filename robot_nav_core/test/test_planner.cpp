#include <gtest/gtest.h>

#include <algorithm>

#include "robot_nav/distance_field.hpp"
#include "robot_nav/planner.hpp"

using namespace robot_nav;

namespace {

const GridShape kShape{60, 60, 0.1, {0.0, 0.0}};

OccupancyGrid empty_map() {
  OccupancyGrid map(kShape);
  for (int i = 0; i < kShape.size(); ++i) map.set_state(kShape.cell_at(i), CellState::Free);
  return map;
}

// A wall at x = 3 m that covers the cells low <= y < high.
void add_wall(OccupancyGrid& map, int low, int high) {
  for (int y = low; y < high; ++y) map.set_state({30, y}, CellState::Occupied);
}

double nearest_obstacle(const OccupancyGrid& map, const std::vector<Point>& path) {
  const Grid<double> field = distance_to_obstacles(map, 2.0);
  double nearest = 2.0;
  for (std::size_t i = 1; i < path.size(); ++i) {
    for (double t = 0.0; t <= 1.0; t += 0.01) {
      const Point p{path[i - 1].x + t * (path[i].x - path[i - 1].x),
                    path[i - 1].y + t * (path[i].y - path[i - 1].y)};
      nearest = std::min(nearest, field.at(kShape.to_cell(p)));
    }
  }
  return nearest;
}

}  // namespace

TEST(Planner, DrivesStraightInAnEmptyRoom) {
  const Point start{1.0, 1.0};
  const Point goal{5.0, 3.0};  // not a multiple of 45 degrees
  const std::vector<Point> path = Planner().plan(empty_map(), start, goal);
  ASSERT_FALSE(path.empty());
  EXPECT_NEAR(path_length(path), distance(start, goal), 0.1);
  EXPECT_DOUBLE_EQ(path.back().x, goal.x);
  EXPECT_DOUBLE_EQ(path.back().y, goal.y);
}

TEST(Planner, GoesAroundAWallAndKeepsItsDistance) {
  OccupancyGrid map = empty_map();
  add_wall(map, 0, 45);
  const PlannerConfig config;
  const std::vector<Point> path = Planner(config).plan(map, {1.0, 1.0}, {5.0, 1.0});
  ASSERT_FALSE(path.empty());
  EXPECT_GT(path_length(path), 7.0);
  EXPECT_GE(nearest_obstacle(map, path), config.min_clearance);
}

TEST(Planner, ReturnsNothingWhenThereIsNoWay) {
  OccupancyGrid map = empty_map();
  add_wall(map, 0, 60);
  EXPECT_TRUE(Planner().plan(map, {1.0, 1.0}, {5.0, 1.0}).empty());
}

TEST(Planner, DoesNotSqueezeThroughAGapThatIsTooNarrow) {
  OccupancyGrid map = empty_map();
  add_wall(map, 0, 30);
  add_wall(map, 33, 60);  // 0.3 m gap for a robot that is 0.4 m wide
  EXPECT_TRUE(Planner().plan(map, {1.0, 3.0}, {5.0, 3.0}).empty());
}

TEST(Planner, PlansThroughUnknownSpace) {
  const OccupancyGrid nothing_seen(kShape);
  EXPECT_FALSE(Planner().plan(nothing_seen, {1.0, 1.0}, {5.0, 5.0}).empty());
}

TEST(Planner, MovesOutWhenTheStartIsTooCloseToAWall) {
  OccupancyGrid map = empty_map();
  add_wall(map, 0, 45);
  EXPECT_FALSE(Planner().plan(map, {2.85, 1.0}, {1.0, 1.0}).empty());
}
