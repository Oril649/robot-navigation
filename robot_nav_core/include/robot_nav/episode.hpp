// One complete run: one random room, one robot, one goal. Used by the demo, tests and benchmark.
#pragma once

#include <cstdint>
#include <functional>
#include <string>

#include "robot_nav/navigator.hpp"
#include "robot_nav/simulator.hpp"

namespace robot_nav {

// How the robot learns its position.
enum class PoseSource {
  ScanMatching,  // wheels corrected by the laser scan: the normal mode
  WheelsOnly,    // wheel odometry without correction
  Truth,         // the true position from the simulator: not possible on a real robot
};

enum class Outcome {
  Reached,     // the robot stopped and really is at the goal
  WrongPlace,  // the robot believes it is at the goal, but it is not
  Collision,
  Timeout,
};

struct EpisodeConfig {
  NavigatorConfig navigator;
  SimulatorConfig simulator;
  PoseSource pose_source = PoseSource::ScanMatching;
  double max_seconds = 180.0;
  double success_distance = 0.30;  // metres from the goal, measured with the true position
};

struct EpisodeResult {
  Outcome outcome = Outcome::Timeout;
  double seconds = 0.0;           // simulated time
  double driven = 0.0;            // metres
  double shortest = 0.0;          // metres, with full knowledge of the room
  double goal_distance = 0.0;     // true distance to the goal at the end
  double mean_position_error = 0.0;
  double max_position_error = 0.0;
  double wall_accuracy = 0.0;     // share of mapped wall cells within 10 cm of a true surface
  double mean_step_ms = 0.0;      // computing time of one control step
};

// Called after every control step, so that the demo can record what happened.
using Observer = std::function<void(double seconds, const Simulator&, const Navigator&, const LaserScan&)>;

EpisodeResult run_episode(std::uint64_t seed, const EpisodeConfig& config,
                          const Observer& observer = {});

std::string to_string(Outcome outcome);
std::string to_string(PoseSource source);

}  // namespace robot_nav
