// A light 2D simulator: a two-wheeled round robot with a laser scanner.
#pragma once

#include <cstdint>

#include "robot_nav/laser_scan.hpp"
#include "robot_nav/random.hpp"
#include "robot_nav/room.hpp"

namespace robot_nav {

struct SimulatorConfig {
  double robot_radius = 0.20;       // metres
  double wheel_separation = 0.30;   // metres
  double max_linear_accel = 1.0;    // m/s^2
  double max_angular_accel = 4.0;   // rad/s^2

  int beams = 180;                  // spread over 360 degrees
  double range_max = 6.0;           // metres
  double range_noise = 0.02;        // standard deviation, metres
  double lost_beam_chance = 0.01;

  double wheel_bias = 0.01;         // each wheel's constant error, standard deviation (1 %)
  double wheel_noise = 0.05;        // random slip in each time step, standard deviation (5 %)
  double slips_per_second = 0.05;   // sudden slips of each wheel
  double slip_seconds = 0.4;        // how long a sudden slip lasts
};

class Simulator {
 public:
  Simulator(Room room, std::uint64_t seed, SimulatorConfig config = {});

  // Moves the robot. After a collision it stays where it is.
  void step(Velocity command, double dt);

  LaserScan scan();

  const Pose& true_pose() const { return true_pose_; }
  // Where the wheels say the robot is. Wrong by the amount of slip.
  const Pose& odometry() const { return odometry_; }
  Velocity velocity() const { return velocity_; }
  bool collided() const { return collided_; }
  double distance_driven() const { return distance_driven_; }
  const Room& room() const { return room_; }

 private:
  struct Wheel {
    double bias = 0.0;
    double slip = 0.0;       // share of the wheel's turning lost in the current sudden slip
    double slip_left = 0.0;  // seconds until it grips again
  };
  // How far the ground moves when this wheel turns by `turned` metres.
  double ground_distance(Wheel& wheel, double turned, double dt);

  Room room_;
  SimulatorConfig config_;
  Random random_;
  Pose true_pose_;
  Pose odometry_;
  Velocity velocity_;
  Wheel left_;
  Wheel right_;
  bool collided_ = false;
  double distance_driven_ = 0.0;
};

}  // namespace robot_nav
