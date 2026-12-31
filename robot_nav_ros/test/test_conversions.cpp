#include <gtest/gtest.h>

#include <limits>

#include "robot_nav_ros/conversions.hpp"

using robot_nav_ros::from_msg;
using robot_nav_ros::to_msg;

TEST(Conversions, PoseSurvivesTheRoundTrip) {
  for (const double theta : {-3.0, -1.0, 0.0, 0.5, 3.1}) {
    const robot_nav::Pose pose = from_msg(to_msg(robot_nav::Pose{1.0, -2.0, theta}));
    EXPECT_NEAR(pose.x, 1.0, 1e-12);
    EXPECT_NEAR(pose.y, -2.0, 1e-12);
    EXPECT_NEAR(pose.theta, theta, 1e-12);
  }
}

TEST(Conversions, MapSurvivesTheRoundTrip) {
  robot_nav::OccupancyGrid map({3, 2, 0.05, {-1.0, 2.0}});
  map.set_state({0, 0}, robot_nav::CellState::Free);
  map.set_state({2, 1}, robot_nav::CellState::Occupied);
  const auto msg = to_msg(map);
  EXPECT_EQ(msg.data[1], -1);
  const robot_nav::OccupancyGrid back = from_msg(msg);
  EXPECT_EQ(back.shape().width, 3);
  EXPECT_NEAR(back.shape().origin.y, 2.0, 1e-12);
  for (int i = 0; i < map.shape().size(); ++i) {
    EXPECT_EQ(back.state(map.shape().cell_at(i)), map.state(map.shape().cell_at(i)));
  }
}

TEST(Conversions, ScanKeepsLostAndOutOfRangeBeams) {
  robot_nav::LaserScan scan;
  scan.angle_increment = 0.1;
  scan.range_max = 6.0;
  scan.ranges = {1.5, std::numeric_limits<double>::infinity(),
                 std::numeric_limits<double>::quiet_NaN()};
  const robot_nav::LaserScan back = from_msg(to_msg(scan));
  EXPECT_NEAR(back.ranges[0], 1.5, 1e-6);
  EXPECT_TRUE(std::isinf(back.ranges[1]));
  EXPECT_TRUE(std::isnan(back.ranges[2]));
}
