#include <gtest/gtest.h>

#include "robot_nav/simulator.hpp"
#include "robot_nav/slam.hpp"

using namespace robot_nav;

TEST(ScanMatching, FindsASmallPoseError) {
  const Room room = random_room(3);
  Simulator simulator(room, 3);
  const Pose truth = simulator.true_pose();
  OccupancyGrid map(room_grid());  // drawn from the robot's own scans, as in a real run
  for (int i = 0; i < 3; ++i) map.add_scan(truth, simulator.scan());
  const Grid<double> field = distance_to_obstacles(map, 0.4);
  const std::vector<Point> points = hit_points(simulator.scan());

  const Pose guess{truth.x + 0.08, truth.y - 0.06, truth.theta + 0.05};
  const Pose found = match_scan(field, points, guess, {});
  EXPECT_LT(distance(position(found), position(truth)), 0.03);
  EXPECT_LT(std::abs(normalize_angle(found.theta - truth.theta)), 0.01);
}

TEST(ScanMatching, KeepsTheGuessWithoutPoints) {
  const Grid<double> field(room_grid(), 0.4);
  const Pose guess{1.0, 2.0, 0.3};
  const Pose found = match_scan(field, {}, guess, {});
  EXPECT_DOUBLE_EQ(found.x, guess.x);
  EXPECT_DOUBLE_EQ(found.theta, guess.theta);
}

// Drive in a circle with slipping wheels. SLAM must end closer to the truth than the wheels do.
TEST(Slam, IsBetterThanTheWheelsAlone) {
  Room room;
  room.boxes = {{-0.2, -0.2, 10.2, 0.0}, {-0.2, 10.0, 10.2, 10.2}, {-0.2, 0.0, 0.0, 10.0},
                {10.0, 0.0, 10.2, 10.0}, {6.5, 6.0, 7.5, 7.0}};
  room.start = {4.0, 4.0, 0.0};
  SimulatorConfig config;
  config.wheel_bias = 0.03;
  Simulator simulator(room, 5, config);
  Slam slam(room_grid(), room.start);
  for (int i = 0; i < 300; ++i) {
    slam.update(simulator.odometry(), simulator.scan());
    simulator.step({0.4, 0.3}, 0.1);
  }
  slam.update(simulator.odometry(), simulator.scan());

  const Point truth = position(simulator.true_pose());
  const double slam_error = distance(position(slam.pose()), truth);
  EXPECT_LT(slam_error, 0.10);
  EXPECT_LT(slam_error, distance(position(simulator.odometry()), truth));
}
