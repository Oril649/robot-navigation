// Runs many random rooms and writes one CSV line per run.
//   benchmark <first seed> <number of rooms> <output.csv> [scan_matching|wheels_only|truth ...]
#include <algorithm>
#include <fstream>
#include <iostream>
#include <string>
#include <vector>

#include "robot_nav/episode.hpp"

using namespace robot_nav;

int main(int argc, char** argv) {
  if (argc < 4) {
    std::cerr << "usage: benchmark <first seed> <rooms> <output.csv> [position source ...]\n";
    return 1;
  }
  const std::uint64_t first_seed = std::stoull(argv[1]);
  const int rooms = std::stoi(argv[2]);
  std::ofstream csv(argv[3]);
  if (!csv) {
    std::cerr << "cannot write " << argv[3] << "\n";
    return 1;
  }
  const std::vector<std::string> wanted(argv + 4, argv + argc);

  csv << "position_source,seed,outcome,seconds,driven_m,shortest_m,goal_distance_m,"
         "mean_position_error_m,max_position_error_m,wall_accuracy,mean_step_ms\n";
  for (const PoseSource source :
       {PoseSource::ScanMatching, PoseSource::WheelsOnly, PoseSource::Truth}) {
    const std::string name = to_string(source);
    if (!wanted.empty() && std::find(wanted.begin(), wanted.end(), name) == wanted.end()) continue;

    EpisodeConfig config;
    config.pose_source = source;
    int reached = 0;
    for (int i = 0; i < rooms; ++i) {
      const std::uint64_t seed = first_seed + i;
      const EpisodeResult r = run_episode(seed, config);
      if (r.outcome == Outcome::Reached) ++reached;
      csv << name << ',' << seed << ',' << to_string(r.outcome) << ',' << r.seconds << ','
          << r.driven << ',' << r.shortest << ',' << r.goal_distance << ','
          << r.mean_position_error << ',' << r.max_position_error << ',' << r.wall_accuracy << ','
          << r.mean_step_ms << std::endl;
    }
    std::cout << name << ": " << reached << " of " << rooms << " goals reached\n";
  }
  return 0;
}
