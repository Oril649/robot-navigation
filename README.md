# Robot navigation in C++ and ROS 2

A simulated robot drives through a room it has never seen. It draws a map with a laser scanner, finds
a way to the goal, and avoids obstacles. The algorithms are written from scratch in C++17, without Nav2 or
Gazebo. ROS 2 nodes connect them.

![The robot maps a room and drives to the goal](docs/demo.gif)

*Left: the true room. Right: what the robot knows. Grey is not seen yet, pink is the laser, orange is
the planned path, green is the goal. This is a recording of the simulator, played faster than real time.*

**Does the robot know where it is?** Not exactly. It knows its start pose and then *estimates* its
position from its wheels and its laser. The simulator adds wheel slip and sensor noise. The true
position is used only to measure the error.

## Quick start

You need Python 3.10 or newer and a C++17 compiler (on a Mac: `xcode-select --install`). The first run
installs CMake and Pillow into a local `.venv` folder.

```bash
./demo.sh
```

This builds the code, runs one room and writes `output/demo.gif`. Try other rooms with `./demo.sh 7`.

```bash
./test.sh
```

This runs all tests: the core library on your computer, then the ROS 2 packages in Docker. If Docker is
not running, it says so and skips the ROS 2 part.

With Docker you can also watch the ROS 2 nodes work, in text form:

```bash
./ros_demo.sh
```

## How it works

```mermaid
flowchart LR
  sim[simulator]
  slam[slam]
  planner[planner]
  controller[controller]
  sim -- "/scan, /odom" --> slam
  sim -- "/scan" --> controller
  sim -- "/goal_pose" --> planner
  slam -- "/map, /estimated_pose" --> planner
  slam -- "/estimated_pose" --> controller
  planner -- "/path, /goal_reached" --> controller
  planner -- "/goal_reached" --> sim
  controller -- "/cmd_vel" --> sim
```

| Part | Method | Code |
|---|---|---|
| Map | Occupancy grid with log-odds, 5 cm cells | [occupancy_grid.cpp](robot_nav_core/src/occupancy_grid.cpp) |
| Position | Wheel odometry corrected by scan matching | [slam.cpp](robot_nav_core/src/slam.cpp) |
| Path | A* that prefers to keep away from walls | [planner.cpp](robot_nav_core/src/planner.cpp) |
| Steering | Pure pursuit | [path_follower.cpp](robot_nav_core/src/path_follower.cpp) |
| Safety | Checks each command against the newest scan | [obstacle_avoidance.cpp](robot_nav_core/src/obstacle_avoidance.cpp) |

- `robot_nav_core` is a plain C++ library with the algorithms and the simulator. It does not need ROS.
- `robot_nav_ros` holds four thin ROS 2 nodes with standard messages, a launch file and parameters.

[EXPLAIN.md](EXPLAIN.md) describes every algorithm in simple words.

## Results

I measured 200 random rooms (seeds 1000 to 1199). I had not used these seeds before. I set the
parameters first and checked them on seeds 1 to 199, where 198 of 199 runs reached the goal. The same
rooms were run three times, each with a different way of knowing the position.

| | Wheels + laser (normal mode) | Wheels only | True position (cheating) |
|---|---|---|---|
| Rooms | 200 | 200 | 200 |
| Goals reached | **199** (99.5 %) | **22** (11.0 %) | **200** (100.0 %) |
| 95 % confidence interval | 97.2 to 99.9 % | 7.4 to 16.1 % | 98.1 to 100.0 % |
| Collisions | 0 | 0 | 0 |
| Stopped at the wrong place | 1 | 147 | 0 |
| Timeouts (180 s) | 0 | 31 | 0 |
| Driven / shortest path, median * | 1.08 | 1.10 | 1.07 |
| Driven / shortest path, worst * | 3.22 | 2.55 | 2.87 |
| Time to goal, median * | 18.1 s | 18.3 s | 18.1 s |
| Position error, average | 4.6 cm | 85.9 cm | 0.0 cm |
| Position error, worst moment | 22.0 cm | 919.1 cm | 0.0 cm |
| Mapped wall cells within 10 cm of a real surface | 98.0 % | 59.2 % | 100.0 % |

\* Only runs that reached the goal.

Failed rooms in normal mode: 1080 (wrong_place).

"Goal reached" means that the robot stopped and its **true** position is within 30 cm of the goal.
Time is simulated time. The raw data is in [results/benchmark.csv](results/benchmark.csv).

What the numbers say:

- **Position estimation matters most.** With wheels only, the robot usually stops at the wrong place.
  The simulated wheels are bad on purpose, so a good real robot would drift less.
- **The one failure (room 1080)** is slow drift. The position error grew steadily to 21 cm, and the
  robot stopped 32 cm from the goal, just outside the 30 cm limit.
- **There were no collisions, even with wrong positions**, because the last safety check uses only the
  laser.
- **Half of the paths are within 8 % of the shortest path, but some are much longer.** In 17 of the 200
  rooms the robot drove more than twice the shortest path. It plans through unknown space, so it
  sometimes tries a way that turns out to be blocked. This also happens with the true position.
- The "shortest path" is found by the same planner with full knowledge of the room, using the same
  safety distance. It is a very good reference, but not a mathematical minimum.

Repeat the measurement with `./benchmark.sh`. It runs 600 simulations, so give it time: on my busy
laptop it took about 20 minutes, split over two processes.

**ROS 2 version:** the 200-room measurement uses the core library in one program. The ROS 2 nodes use
the same classes, but messages arrive with small delays. I ran them in the Docker image in room 12 and
in nine new rooms (seeds 2000 to 2008). All ten runs reached the goal without a collision. That shows
that the nodes work, but ten runs are too few to give a success rate.

## Limits

- Everything is simulated. The code has never run on a real robot.
- Nothing in the room moves except the robot.
- The robot knows its start pose and the size of the map.
- It does not repair old map errors (no loop closure), so errors can grow in larger buildings.
- The laser is ideal in one way: all beams are measured at the same moment, even while turning.
- It drives to one goal. It does not explore the whole room.
- Rooms without a route of at least 70 cm width are not used.

## Continuous integration

[The GitHub Actions workflow](.github/workflows/ci.yml) builds and tests the core library on Linux and
macOS, and the ROS 2 packages in the official Jazzy image. **It has not run on GitHub yet.**

## Licence

[MIT](LICENSE)

The first version was built with the help of Claude Code.
