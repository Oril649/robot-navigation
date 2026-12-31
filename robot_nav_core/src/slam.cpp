#include "robot_nav/slam.hpp"

#include <algorithm>
#include <cmath>

namespace robot_nav {
namespace {

constexpr double kFieldReach = 0.4;  // metres; further from a wall than this counts as no fit

// Distance to the nearest wall at any point, interpolated between the four closest cell centres.
double distance_at(const Grid<double>& field, Point p) {
  const GridShape& shape = field.shape();
  const double fx = (p.x - shape.origin.x) / shape.resolution - 0.5;
  const double fy = (p.y - shape.origin.y) / shape.resolution - 0.5;
  const Cell c{static_cast<int>(std::floor(fx)), static_cast<int>(std::floor(fy))};
  if (!shape.contains(c) || !shape.contains({c.x + 1, c.y + 1})) return kFieldReach;
  const double tx = fx - c.x;
  const double ty = fy - c.y;
  return (1 - ty) * ((1 - tx) * field.at(c) + tx * field.at({c.x + 1, c.y})) +
         ty * ((1 - tx) * field.at({c.x, c.y + 1}) + tx * field.at({c.x + 1, c.y + 1}));
}

// 1 = every point lies exactly on a mapped wall, 0 = no point is near one.
double fit(const Grid<double>& field, const std::vector<Point>& points, const Pose& pose,
           double sigma) {
  double sum = 0.0;
  for (const Point& p : points) {
    const double d = distance_at(field, transform(pose, p));
    sum += std::exp(-0.5 * d * d / (sigma * sigma));
  }
  return sum / static_cast<double>(points.size());
}

}  // namespace

Pose match_scan(const Grid<double>& distance_field, const std::vector<Point>& points,
                const Pose& guess, const ScanMatchConfig& config) {
  if (points.size() < 20) return guess;  // too little to compare

  // Good fit, minus a penalty for moving away from what the wheels say.
  const auto score = [&](const Pose& pose) {
    const double linear = distance(position(pose), position(guess)) / config.prior_linear_sigma;
    const double angular = normalize_angle(pose.theta - guess.theta) / config.prior_angular_sigma;
    return fit(distance_field, points, pose, config.sigma) -
           0.05 * (linear * linear + angular * angular);
  };

  // Hill climbing: try a small step in each direction, take the best one, and repeat.
  // When no step helps any more, halve the step size.
  Pose best = guess;
  double best_score = score(best);
  double linear_step = config.linear_step;
  double angular_step = config.angular_step;
  for (int level = 0; level <= config.halvings; ++level) {
    for (int iteration = 0; iteration < 20; ++iteration) {
      const Pose center = best;
      const Pose steps[] = {{linear_step, 0, 0},  {-linear_step, 0, 0}, {0, linear_step, 0},
                            {0, -linear_step, 0}, {0, 0, angular_step}, {0, 0, -angular_step}};
      bool improved = false;
      for (const Pose& s : steps) {
        const Pose option{center.x + s.x, center.y + s.y, normalize_angle(center.theta + s.theta)};
        const double option_score = score(option);
        if (option_score > best_score) {
          best_score = option_score;
          best = option;
          improved = true;
        }
      }
      if (!improved) break;
    }
    linear_step *= 0.5;
    angular_step *= 0.5;
  }
  return best;
}

Slam::Slam(GridShape shape, const Pose& start, SlamConfig config)
    : config_(config), map_(shape, config.mapping), pose_(start), last_mapped_pose_(start) {}

Pose Slam::update(const Pose& odometry, const LaserScan& scan) {
  // 1. Predict. Only the change since last time matters, not the absolute wheel pose.
  if (has_odometry_) pose_ = compose(pose_, motion_between(last_odometry_, odometry));
  last_odometry_ = odometry;
  has_odometry_ = true;

  // 2. Correct. This needs a map to compare with.
  if (config_.use_scan_matching && scans_mapped_ > 0) {
    pose_ = match_scan(distance_field_, hit_points(scan), pose_, config_.matching);
  }

  // 3. Map, but only after some motion. Standing still would add the same view again and again
  //    and make the map too sure of itself. The first scans are the exception: a cell needs
  //    more than one hit, and at the start the pose is known.
  const bool moved =
      distance(position(pose_), position(last_mapped_pose_)) > config_.map_every_distance ||
      std::abs(normalize_angle(pose_.theta - last_mapped_pose_.theta)) > config_.map_every_angle;
  if (scans_mapped_ < 3 || moved) {
    map_.add_scan(pose_, scan);
    distance_field_ = distance_to_obstacles(map_, kFieldReach);
    last_mapped_pose_ = pose_;
    ++scans_mapped_;
  }
  return pose_;
}

}  // namespace robot_nav
