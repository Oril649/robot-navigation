// Translation between ROS messages and the types of the core library.
#pragma once

#include <cmath>
#include <vector>

#include "geometry_msgs/msg/pose.hpp"
#include "geometry_msgs/msg/transform.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "nav_msgs/msg/path.hpp"
#include "robot_nav/occupancy_grid.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"

namespace robot_nav_ros {

// ROS stores rotations as quaternions. For a flat floor only z and w are needed.
inline geometry_msgs::msg::Pose to_msg(const robot_nav::Pose& pose) {
  geometry_msgs::msg::Pose msg;
  msg.position.x = pose.x;
  msg.position.y = pose.y;
  msg.orientation.z = std::sin(0.5 * pose.theta);
  msg.orientation.w = std::cos(0.5 * pose.theta);
  return msg;
}

inline robot_nav::Pose from_msg(const geometry_msgs::msg::Pose& msg) {
  return {msg.position.x, msg.position.y,
          robot_nav::normalize_angle(2.0 * std::atan2(msg.orientation.z, msg.orientation.w))};
}

inline geometry_msgs::msg::Transform to_transform_msg(const robot_nav::Pose& pose) {
  const geometry_msgs::msg::Pose p = to_msg(pose);
  geometry_msgs::msg::Transform msg;
  msg.translation.x = p.position.x;
  msg.translation.y = p.position.y;
  msg.rotation = p.orientation;
  return msg;
}

inline sensor_msgs::msg::LaserScan to_msg(const robot_nav::LaserScan& scan) {
  sensor_msgs::msg::LaserScan msg;
  msg.angle_min = static_cast<float>(scan.angle_min);
  msg.angle_increment = static_cast<float>(scan.angle_increment);
  msg.angle_max = static_cast<float>(scan.angle(scan.ranges.size() - 1));
  msg.range_min = 0.0F;
  msg.range_max = static_cast<float>(scan.range_max);
  msg.ranges.assign(scan.ranges.begin(), scan.ranges.end());
  return msg;
}

inline robot_nav::LaserScan from_msg(const sensor_msgs::msg::LaserScan& msg) {
  robot_nav::LaserScan scan;
  scan.angle_min = msg.angle_min;
  scan.angle_increment = msg.angle_increment;
  scan.range_max = msg.range_max;
  scan.ranges.assign(msg.ranges.begin(), msg.ranges.end());
  return scan;
}

// In a ROS map message, -1 is unknown and 0 to 100 is the chance that a cell is occupied.
inline nav_msgs::msg::OccupancyGrid to_msg(const robot_nav::OccupancyGrid& map) {
  const robot_nav::GridShape& shape = map.shape();
  nav_msgs::msg::OccupancyGrid msg;
  msg.info.resolution = static_cast<float>(shape.resolution);
  msg.info.width = shape.width;
  msg.info.height = shape.height;
  msg.info.origin.position.x = shape.origin.x;
  msg.info.origin.position.y = shape.origin.y;
  msg.info.origin.orientation.w = 1.0;
  msg.data.resize(shape.size());
  for (int i = 0; i < shape.size(); ++i) {
    const robot_nav::Cell c = shape.cell_at(i);
    const bool unknown = map.state(c) == robot_nav::CellState::Unknown;
    msg.data[i] = static_cast<int8_t>(unknown ? -1 : std::lround(100.0 * map.probability(c)));
  }
  return msg;
}

inline robot_nav::OccupancyGrid from_msg(const nav_msgs::msg::OccupancyGrid& msg) {
  constexpr int kOccupied = 65;  // the usual ROS threshold
  robot_nav::GridShape shape;
  shape.width = static_cast<int>(msg.info.width);
  shape.height = static_cast<int>(msg.info.height);
  shape.resolution = msg.info.resolution;
  shape.origin = {msg.info.origin.position.x, msg.info.origin.position.y};
  robot_nav::OccupancyGrid map(shape);
  for (int i = 0; i < shape.size(); ++i) {
    if (msg.data[i] < 0) continue;  // unknown, as in a new map
    map.set_state(shape.cell_at(i), msg.data[i] >= kOccupied ? robot_nav::CellState::Occupied
                                                            : robot_nav::CellState::Free);
  }
  return map;
}

inline nav_msgs::msg::Path to_msg(const std::vector<robot_nav::Point>& path) {
  nav_msgs::msg::Path msg;
  for (const robot_nav::Point& p : path) {
    geometry_msgs::msg::PoseStamped stamped;
    stamped.pose = to_msg(robot_nav::Pose{p.x, p.y, 0.0});
    msg.poses.push_back(stamped);
  }
  return msg;
}

inline std::vector<robot_nav::Point> from_msg(const nav_msgs::msg::Path& msg) {
  std::vector<robot_nav::Point> path;
  for (const auto& stamped : msg.poses) {
    path.push_back({stamped.pose.position.x, stamped.pose.position.y});
  }
  return path;
}

}  // namespace robot_nav_ros
