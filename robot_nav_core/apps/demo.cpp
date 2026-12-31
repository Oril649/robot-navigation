// Runs one room, prints the result and records every step for tools/make_gif.py.
//   demo <seed> <recording.txt>
#include <fstream>
#include <iostream>
#include <string>

#include "robot_nav/episode.hpp"

using namespace robot_nav;

namespace {

// One character per cell: '.' unknown, ' ' free, '#' occupied.
void write_map(std::ostream& out, const OccupancyGrid& map) {
  std::string cells;
  for (int i = 0; i < map.shape().size(); ++i) {
    const CellState state = map.state(map.shape().cell_at(i));
    cells += state == CellState::Unknown ? '.' : state == CellState::Free ? ' ' : '#';
  }
  out << "map " << cells << "\n";
}

}  // namespace

int main(int argc, char** argv) {
  if (argc != 3) {
    std::cerr << "usage: demo <seed> <recording.txt>\n";
    return 1;
  }
  const std::uint64_t seed = std::stoull(argv[1]);
  std::ofstream out(argv[2]);
  if (!out) {
    std::cerr << "cannot write " << argv[2] << "\n";
    return 1;
  }

  const Room room = random_room(seed);
  const GridShape grid = room_grid();
  out << "grid " << grid.width << ' ' << grid.height << ' ' << grid.resolution << ' '
      << grid.origin.x << ' ' << grid.origin.y << "\n";
  for (const Box& b : room.boxes) {
    out << "box " << b.min_x << ' ' << b.min_y << ' ' << b.max_x << ' ' << b.max_y << "\n";
  }
  for (const Pillar& p : room.pillars) {
    out << "pillar " << p.center.x << ' ' << p.center.y << ' ' << p.radius << "\n";
  }
  out << "goal " << room.goal.x << ' ' << room.goal.y << "\n";

  const auto record = [&](double seconds, const Simulator& simulator, const Navigator& navigator,
                          const LaserScan& scan) {
    const Pose& t = simulator.true_pose();
    const Pose& e = navigator.pose();
    out << "step " << seconds << ' ' << t.x << ' ' << t.y << ' ' << t.theta << ' ' << e.x << ' '
        << e.y << ' ' << e.theta << "\nscan";
    for (const Point& p : hit_points(scan)) out << ' ' << p.x << ' ' << p.y;
    out << "\npath";
    for (const Point& p : navigator.path()) out << ' ' << p.x << ' ' << p.y;
    out << "\n";
    write_map(out, navigator.map());
  };

  const EpisodeResult r = run_episode(seed, {}, record);
  std::cout << "Room " << seed << ": " << to_string(r.outcome) << "\n"
            << "  time            " << r.seconds << " s (simulated)\n"
            << "  driven          " << r.driven << " m (shortest path " << r.shortest << " m)\n"
            << "  position error  " << 100 * r.mean_position_error << " cm on average, "
            << 100 * r.max_position_error << " cm at worst\n"
            << "  final distance  " << 100 * r.goal_distance << " cm from the goal\n";
  return r.outcome == Outcome::Reached ? 0 : 2;
}
