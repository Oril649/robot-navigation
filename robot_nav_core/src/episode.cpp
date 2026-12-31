#include "robot_nav/episode.hpp"

#include <algorithm>
#include <chrono>

namespace robot_nav {
namespace {

constexpr double kControlPeriod = 0.1;     // seconds: one laser scan and one command
constexpr int kPhysicsStepsPerControl = 5;  // the simulator moves in steps of 0.02 s

// Share of the mapped wall cells that are within 10 cm of a real surface.
double wall_accuracy(const OccupancyGrid& map, const Room& room) {
  int walls = 0;
  int correct = 0;
  for (int i = 0; i < map.shape().size(); ++i) {
    const Cell c = map.shape().cell_at(i);
    if (map.state(c) != CellState::Occupied) continue;
    ++walls;
    if (room.clearance(map.shape().to_center(c)) < 0.10) ++correct;
  }
  return walls == 0 ? 0.0 : static_cast<double>(correct) / walls;
}

}  // namespace

EpisodeResult run_episode(std::uint64_t seed, const EpisodeConfig& config,
                          const Observer& observer) {
  const Room room = random_room(seed);
  Simulator simulator(room, seed, config.simulator);

  NavigatorConfig navigator_config = config.navigator;
  navigator_config.slam.use_scan_matching = config.pose_source == PoseSource::ScanMatching;
  Navigator navigator(room_grid(), room.start, room.goal, navigator_config);

  EpisodeResult result;
  result.shortest = shortest_path_length(room, navigator_config.planner.min_clearance);

  int steps = 0;
  double error_sum = 0.0;
  double computing_ms = 0.0;
  while (result.seconds < config.max_seconds) {
    const LaserScan scan = simulator.scan();
    const Pose measured = config.pose_source == PoseSource::Truth ? simulator.true_pose()
                                                                  : simulator.odometry();
    const auto begin = std::chrono::steady_clock::now();
    const Velocity command = navigator.step(measured, scan);
    const std::chrono::duration<double, std::milli> elapsed =
        std::chrono::steady_clock::now() - begin;

    ++steps;
    computing_ms += elapsed.count();
    const double error = distance(position(navigator.pose()), position(simulator.true_pose()));
    error_sum += error;
    result.max_position_error = std::max(result.max_position_error, error);
    if (observer) observer(result.seconds, simulator, navigator, scan);

    if (navigator.at_goal()) break;
    for (int i = 0; i < kPhysicsStepsPerControl; ++i) {
      simulator.step(command, kControlPeriod / kPhysicsStepsPerControl);
    }
    result.seconds += kControlPeriod;
    if (simulator.collided()) break;
  }

  result.driven = simulator.distance_driven();
  result.goal_distance = distance(position(simulator.true_pose()), room.goal);
  result.mean_position_error = error_sum / steps;
  result.mean_step_ms = computing_ms / steps;
  result.wall_accuracy = wall_accuracy(navigator.map(), room);

  if (simulator.collided()) {
    result.outcome = Outcome::Collision;
  } else if (!navigator.at_goal()) {
    result.outcome = Outcome::Timeout;
  } else {
    result.outcome = result.goal_distance <= config.success_distance ? Outcome::Reached
                                                                    : Outcome::WrongPlace;
  }
  return result;
}

std::string to_string(Outcome outcome) {
  switch (outcome) {
    case Outcome::Reached: return "reached";
    case Outcome::WrongPlace: return "wrong_place";
    case Outcome::Collision: return "collision";
    case Outcome::Timeout: return "timeout";
  }
  return "unknown";
}

std::string to_string(PoseSource source) {
  switch (source) {
    case PoseSource::ScanMatching: return "scan_matching";
    case PoseSource::WheelsOnly: return "wheels_only";
    case PoseSource::Truth: return "truth";
  }
  return "unknown";
}

}  // namespace robot_nav
