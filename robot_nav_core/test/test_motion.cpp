#include <gtest/gtest.h>

#include "robot_nav/obstacle_avoidance.hpp"
#include "robot_nav/path_follower.hpp"

using namespace robot_nav;

TEST(PathFollower, LookaheadPointIsOnThePathAhead) {
  const PathFollower follower;  // lookahead 0.45 m
  const Point p = follower.lookahead_point({1.0, 0.2}, {{0, 0}, {5, 0}});
  EXPECT_NEAR(p.x, 1.45, 1e-9);
  EXPECT_NEAR(p.y, 0.0, 1e-9);
}

TEST(PathFollower, TurnsTowardsThePath) {
  const PathFollower follower;
  EXPECT_GT(follower.follow({1.0, -0.1, 0.0}, {{0, 0}, {5, 0}}).angular, 0.0);
  EXPECT_LT(follower.follow({1.0, 0.1, 0.0}, {{0, 0}, {5, 0}}).angular, 0.0);
}

TEST(PathFollower, TurnsOnTheSpotWhenThePathIsBehind) {
  const Velocity v = PathFollower().follow({3.0, 0.0, 0.0}, {{3, 0}, {0, 0}});
  EXPECT_DOUBLE_EQ(v.linear, 0.0);
  EXPECT_NE(v.angular, 0.0);
}

TEST(PathFollower, StopsWithoutAPath) {
  const Velocity v = PathFollower().follow({}, {});
  EXPECT_DOUBLE_EQ(v.linear, 0.0);
  EXPECT_DOUBLE_EQ(v.angular, 0.0);
}

TEST(PathFollower, ReachesTheEndOfAnLShapedPath) {
  const PathFollower follower;
  const std::vector<Point> path{{0, 0}, {2, 0}, {2, 2}};
  Pose pose{0.0, 0.3, 0.0};
  for (int i = 0; i < 300 && distance(position(pose), path.back()) > 0.1; ++i) {
    pose = integrate(pose, follower.follow(pose, path), 0.1);
  }
  EXPECT_LE(distance(position(pose), path.back()), 0.1);
}

TEST(ObstacleAvoidance, LeavesASafeCommandAlone) {
  const Velocity v = ObstacleAvoidance().make_safe({0.5, 0.2}, {{3.0, 0.0}, {0.0, 1.0}});
  EXPECT_DOUBLE_EQ(v.linear, 0.5);
  EXPECT_DOUBLE_EQ(v.angular, 0.2);
}

TEST(ObstacleAvoidance, SteersAroundAnObstacle) {
  const ObstacleAvoidance avoidance;
  const std::vector<Point> obstacles{{0.6, 0.1}};
  ASSERT_FALSE(avoidance.is_safe({0.5, 0.0}, obstacles));
  const Velocity v = avoidance.make_safe({0.5, 0.0}, obstacles);
  EXPECT_GT(v.linear, 0.0);
  EXPECT_TRUE(avoidance.is_safe(v, obstacles));
}

// Ask for full speed towards a wall for 20 seconds. The robot may turn, but must not touch it.
TEST(ObstacleAvoidance, NeverDrivesIntoAWall) {
  const ObstacleAvoidance avoidance;
  Pose pose;
  for (int i = 0; i < 200; ++i) {
    std::vector<Point> seen;
    for (double y = -20.0; y <= 20.0; y += 0.05) {
      const Pose in_robot_frame = motion_between(pose, {1.5, y, 0.0});
      seen.push_back(position(in_robot_frame));
    }
    pose = integrate(pose, avoidance.make_safe({0.5, 0.0}, seen), 0.1);
    ASSERT_LT(pose.x, 1.5 - 0.20) << "robot radius is 0.20 m";
  }
}
