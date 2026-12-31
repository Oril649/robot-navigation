#include <gtest/gtest.h>

#include "robot_nav/grid.hpp"

using namespace robot_nav;

TEST(Geometry, AnglesAreWrapped) {
  EXPECT_NEAR(normalize_angle(3.0 * kPi / 2.0), -kPi / 2.0, 1e-12);
  EXPECT_NEAR(normalize_angle(-5.0 * kPi / 2.0), -kPi / 2.0, 1e-12);
}

TEST(Geometry, ComposeAndMotionBetweenAreOpposites) {
  const Pose a{1.0, 2.0, 0.7};
  const Pose motion{0.5, -0.2, 2.9};
  const Pose back = motion_between(a, compose(a, motion));
  EXPECT_NEAR(back.x, motion.x, 1e-12);
  EXPECT_NEAR(back.y, motion.y, 1e-12);
  EXPECT_NEAR(back.theta, motion.theta, 1e-12);
}

TEST(Geometry, TransformTurnsThenMoves) {
  const Point p = transform({1.0, 1.0, kPi / 2.0}, {2.0, 0.0});
  EXPECT_NEAR(p.x, 1.0, 1e-12);
  EXPECT_NEAR(p.y, 3.0, 1e-12);
}

TEST(Grid, PointsAndCellsAgree) {
  const GridShape shape{20, 10, 0.1, {-1.0, -0.5}};
  EXPECT_EQ(shape.to_cell({-0.99, -0.49}), (Cell{0, 0}));
  EXPECT_FALSE(shape.contains(shape.to_cell({-1.01, 0.0})));
  for (int i = 0; i < shape.size(); ++i) {
    EXPECT_EQ(shape.to_cell(shape.to_center(shape.cell_at(i))), shape.cell_at(i));
  }
}

TEST(Grid, LineIsConnectedAndIncludesBothEnds) {
  for (const Cell end : {Cell{7, 3}, Cell{-3, 8}, Cell{-5, -5}, Cell{0, -6}, Cell{0, 0}}) {
    const std::vector<Cell> line = cells_on_line({0, 0}, end);
    EXPECT_EQ(line.front(), (Cell{0, 0}));
    EXPECT_EQ(line.back(), end);
    for (std::size_t i = 1; i < line.size(); ++i) {
      EXPECT_LE(std::abs(line[i].x - line[i - 1].x), 1);
      EXPECT_LE(std::abs(line[i].y - line[i - 1].y), 1);
    }
  }
}
