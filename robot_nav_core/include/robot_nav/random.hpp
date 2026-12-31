// Random numbers that are the same on every computer for the same seed.
// (std::normal_distribution gives different numbers on macOS and Linux.)
#pragma once

#include <cmath>
#include <cstdint>
#include <random>

#include "robot_nav/geometry.hpp"

namespace robot_nav {

class Random {
 public:
  explicit Random(std::uint64_t seed) : engine_(seed) {}

  double uniform(double low, double high) {
    const double unit = static_cast<double>(engine_() >> 11) * 0x1.0p-53;  // in [0, 1)
    return low + unit * (high - low);
  }
  int integer(int low, int high) {  // both ends included
    return low + static_cast<int>(uniform(0.0, 1.0) * (high - low + 1));
  }
  bool chance(double probability) { return uniform(0.0, 1.0) < probability; }

  double normal(double sigma) {  // Box-Muller transform
    const double u = 1.0 - uniform(0.0, 1.0);  // in (0, 1], so that log(u) is finite
    const double v = uniform(0.0, 2.0 * kPi);
    return sigma * std::sqrt(-2.0 * std::log(u)) * std::cos(v);
  }

 private:
  std::mt19937_64 engine_;
};

}  // namespace robot_nav
