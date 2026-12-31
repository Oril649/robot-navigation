#include <gtest/gtest.h>

#include "robot_nav/simulator.hpp"

using namespace robot_nav;

namespace {

Room empty_room() {
  Room room;
  room.boxes = {{-0.2, -0.2, 10.2, 0.0}, {-0.2, 10.0, 10.2, 10.2}, {-0.2, 0.0, 0.0, 10.0},
                {10.0, 0.0, 10.2, 10.0}};
  room.start = {5.0, 5.0, 0.0};
  room.goal = {8.0, 8.0};
  return room;
}

SimulatorConfig perfect() {
  SimulatorConfig config;
  config.range_max = 20.0;
  config.range_noise = config.lost_beam_chance = 0.0;
  config.wheel_bias = config.wheel_noise = config.slips_per_second = 0.0;
  return config;
}

}  // namespace

TEST(Room, RaysHitBoxesAndPillars) {
  Room room = empty_room();
  EXPECT_NEAR(room.ray_distance({5.0, 5.0}, 0.0), 5.0, 1e-9);
  room.pillars.push_back({{7.0, 5.0}, 0.5});
  EXPECT_NEAR(room.ray_distance({5.0, 5.0}, 0.0), 1.5, 1e-9);
  EXPECT_NEAR(room.ray_distance({5.0, 5.0}, kPi), 5.0, 1e-9);  // the pillar is behind
  EXPECT_NEAR(room.clearance({7.0, 6.0}), 0.5, 1e-9);
}

TEST(Room, SameSeedGivesSameRoom) {
  const Room a = random_room(7);
  const Room b = random_room(7);
  EXPECT_EQ(a.boxes.size(), b.boxes.size());
  EXPECT_DOUBLE_EQ(a.goal.x, b.goal.x);
  EXPECT_NE(a.goal.x, random_room(8).goal.x);
}

TEST(Simulator, WithoutNoiseWheelsAndTruthAgree) {
  Simulator simulator(empty_room(), 1, perfect());
  for (int i = 0; i < 200; ++i) simulator.step({0.4, 0.3}, 0.02);
  EXPECT_NEAR(distance(position(simulator.true_pose()), position(simulator.odometry())), 0.0, 1e-9);
  EXPECT_GT(simulator.distance_driven(), 1.0);
}

TEST(Simulator, SlipMakesTheWheelsWrong) {
  SimulatorConfig config = perfect();
  config.slips_per_second = 1.0;
  Simulator simulator(empty_room(), 1, config);
  for (int i = 0; i < 300; ++i) simulator.step({0.4, 0.0}, 0.02);
  EXPECT_GT(distance(position(simulator.true_pose()), position(simulator.odometry())), 0.05);
}

TEST(Simulator, SpeedChangesGradually) {
  Simulator simulator(empty_room(), 1, perfect());
  simulator.step({0.5, 0.0}, 0.1);
  EXPECT_NEAR(simulator.velocity().linear, 0.1, 1e-9);  // 1 m/s^2 for 0.1 s
}

TEST(Simulator, NoticesACollisionAndStops) {
  Simulator simulator(empty_room(), 1, perfect());
  for (int i = 0; i < 1000; ++i) simulator.step({0.5, 0.0}, 0.02);
  EXPECT_TRUE(simulator.collided());
  EXPECT_NEAR(simulator.true_pose().x, 9.8, 0.02);
}

TEST(Simulator, LaserNoiseHasTheRequestedSize) {
  SimulatorConfig config = perfect();
  config.range_noise = 0.05;
  Simulator simulator(empty_room(), 1, config);
  const Room room = empty_room();
  double sum = 0.0;
  int count = 0;
  for (int k = 0; k < 20; ++k) {
    const LaserScan scan = simulator.scan();
    for (std::size_t i = 0; i < scan.ranges.size(); ++i) {
      const double error = scan.ranges[i] - room.ray_distance({5.0, 5.0}, scan.angle(i));
      sum += error * error;
      ++count;
    }
  }
  EXPECT_NEAR(std::sqrt(sum / count), 0.05, 0.005);
}
