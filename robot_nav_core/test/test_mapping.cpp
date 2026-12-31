#include <gtest/gtest.h>

#include <limits>

#include "robot_nav/distance_field.hpp"

using namespace robot_nav;

namespace {

const GridShape kShape{40, 40, 0.1, {0.0, 0.0}};
const Pose kRobot{1.05, 2.05, 0.0};

LaserScan one_beam(double range) {
  LaserScan scan;
  scan.angle_min = 0.0;
  scan.range_max = 2.0;
  scan.ranges = {range};
  return scan;
}

CellState state_at(const OccupancyGrid& map, double x, double y) {
  return map.state(map.shape().to_cell({x, y}));
}

}  // namespace

TEST(Mapping, BeamMarksFreeSpaceThenWallThenNothing) {
  OccupancyGrid map(kShape);
  map.add_scan(kRobot, one_beam(1.0));
  EXPECT_EQ(state_at(map, 1.55, 2.05), CellState::Free);
  EXPECT_EQ(state_at(map, 2.05, 2.05), CellState::Occupied);
  EXPECT_EQ(state_at(map, 2.55, 2.05), CellState::Unknown);  // behind the wall
}

TEST(Mapping, BeamWithoutEchoOnlyMarksFreeSpace) {
  OccupancyGrid map(kShape);
  map.add_scan(kRobot, one_beam(std::numeric_limits<double>::infinity()));
  EXPECT_EQ(state_at(map, 2.95, 2.05), CellState::Free);
  for (int i = 0; i < kShape.size(); ++i) {
    EXPECT_NE(map.state(kShape.cell_at(i)), CellState::Occupied);
  }
}

TEST(Mapping, LostBeamChangesNothing) {
  OccupancyGrid map(kShape);
  map.add_scan(kRobot, one_beam(std::numeric_limits<double>::quiet_NaN()));
  for (int i = 0; i < kShape.size(); ++i) {
    EXPECT_DOUBLE_EQ(map.probability(kShape.cell_at(i)), 0.5);
  }
}

TEST(Mapping, NewEvidenceCanOverruleOldEvidence) {
  OccupancyGrid map(kShape);
  for (int i = 0; i < 100; ++i) map.add_scan(kRobot, one_beam(1.0));
  EXPECT_EQ(state_at(map, 2.05, 2.05), CellState::Occupied);
  for (int i = 0; i < 15; ++i) map.add_scan(kRobot, one_beam(1.5));
  EXPECT_EQ(state_at(map, 2.05, 2.05), CellState::Free);
}

TEST(DistanceField, MatchesBruteForce) {
  OccupancyGrid map(kShape);
  const std::vector<Cell> walls{{5, 5}, {6, 5}, {30, 12}, {17, 33}, {39, 39}};
  for (const Cell c : walls) map.set_state(c, CellState::Occupied);
  const Grid<double> field = distance_to_obstacles(map, 1.5);
  for (int i = 0; i < kShape.size(); ++i) {
    const Cell c = kShape.cell_at(i);
    double expected = 1.5;
    for (const Cell w : walls) {
      expected = std::min(expected, distance(kShape.to_center(c), kShape.to_center(w)));
    }
    EXPECT_NEAR(field.at(c), expected, 1e-9);
  }
}
