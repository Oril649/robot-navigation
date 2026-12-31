#include "robot_nav/simulator.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <utility>

namespace robot_nav {
namespace {

// Moves `current` towards `target` by at most `max_change`.
double approach(double current, double target, double max_change) {
  return current + std::clamp(target - current, -max_change, max_change);
}

// The robot's motion when its wheels roll these distances.
Pose wheel_motion(double left, double right, double separation) {
  return integrate({}, {0.5 * (left + right), (right - left) / separation}, 1.0);
}

}  // namespace

Simulator::Simulator(Room room, std::uint64_t seed, SimulatorConfig config)
    : room_(std::move(room)),
      config_(config),
      random_(seed),
      true_pose_(room_.start),
      odometry_(room_.start) {
  left_.bias = random_.normal(config_.wheel_bias);
  right_.bias = random_.normal(config_.wheel_bias);
}

double Simulator::ground_distance(Wheel& wheel, double turned, double dt) {
  wheel.slip_left -= dt;
  if (wheel.slip_left <= 0.0) {
    wheel.slip = 0.0;
    if (random_.chance(config_.slips_per_second * dt)) {
      wheel.slip = random_.uniform(0.2, 0.6);
      wheel.slip_left = config_.slip_seconds;
    }
  }
  return turned * (1.0 - wheel.slip) * (1.0 + wheel.bias + random_.normal(config_.wheel_noise));
}

void Simulator::step(Velocity command, double dt) {
  if (collided_) {
    velocity_ = {};
    return;
  }
  velocity_.linear = approach(velocity_.linear, command.linear, config_.max_linear_accel * dt);
  velocity_.angular = approach(velocity_.angular, command.angular, config_.max_angular_accel * dt);

  // How far each wheel turns. This is what the wheel sensors measure.
  const double half_turn = 0.5 * velocity_.angular * config_.wheel_separation;
  const double left_turned = (velocity_.linear - half_turn) * dt;
  const double right_turned = (velocity_.linear + half_turn) * dt;
  odometry_ = compose(odometry_, wheel_motion(left_turned, right_turned, config_.wheel_separation));

  // How far the robot really moves: the wheels slip.
  const double left_ground = ground_distance(left_, left_turned, dt);
  const double right_ground = ground_distance(right_, right_turned, dt);
  true_pose_ = compose(true_pose_, wheel_motion(left_ground, right_ground, config_.wheel_separation));
  distance_driven_ += std::abs(0.5 * (left_ground + right_ground));

  collided_ = room_.clearance(position(true_pose_)) < config_.robot_radius;
}

LaserScan Simulator::scan() {
  LaserScan scan;
  scan.angle_increment = 2.0 * kPi / config_.beams;
  scan.range_max = config_.range_max;
  scan.ranges.reserve(config_.beams);
  for (int i = 0; i < config_.beams; ++i) {
    double range = room_.ray_distance(position(true_pose_), true_pose_.theta + scan.angle(i));
    if (random_.chance(config_.lost_beam_chance)) {
      range = std::numeric_limits<double>::quiet_NaN();
    } else if (range >= config_.range_max) {
      range = std::numeric_limits<double>::infinity();
    } else {
      range = std::max(0.0, range + random_.normal(config_.range_noise));
    }
    scan.ranges.push_back(range);
  }
  return scan;
}

}  // namespace robot_nav
