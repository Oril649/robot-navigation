# How it works

This file explains the project. Read it next to the
code. Each section names the file it talks about.

## The big picture

Ten times per second the robot does this:

1. **Where am I?** Wheels give a first guess, the laser corrects it. (`slam.cpp`)
2. **What is around me?** Add the laser scan to the map. (`occupancy_grid.cpp`)
3. **How do I get there?** Once per second, find a path in the map. (`planner.cpp`)
4. **Which way do I steer now?** Follow the path. (`path_follower.cpp`)
5. **Is that safe?** Check the command against the newest laser scan. (`obstacle_avoidance.cpp`)

`navigator.cpp` runs these five steps in one program. That is what the tests and the benchmark use.
In ROS 2 the same classes are spread over nodes that talk through messages.

The robot is told three things: its start pose, the goal in the same coordinates, and the size of
the map. It is **not** told where the walls are, and it does **not** get its true position.

## The algorithms

### The simulator (`simulator.cpp`, `room.cpp`)

The robot is a circle with two driven wheels (a "differential drive"). The same speed on both wheels
drives straight; different speeds turn.

- *Forward speed* = average of the two wheels.
- *Turn rate* = (right - left) / distance between the wheels.

The wheel sensors measure how far the wheels **turn**. The robot moves how far the ground **passes**.
Slip makes these two different, in three ways: a constant error of about 1 % per wheel, random noise,
and sudden slips where a wheel loses 20 to 60 % of its grip for 0.4 s.

The laser sends 180 rays in a circle and computes where each one hits a box or a pillar. Then it adds
noise (2 cm) and loses 1 % of the readings.

**Why my own simulator?** Gazebo is too heavy for my computer. A small one also runs much faster than
real time, so hundreds of rooms can be tested, and the same seed always gives the same run.

### The map (`occupancy_grid.cpp`)

The floor is divided into 5 cm cells. Each cell holds one number: how sure we are that something
stands there. For every laser beam:

- cells along the beam become more likely **free** (-0.4),
- the cell where it ends becomes more likely **occupied** (+0.85).

The number is a *log-odds* value: `log(p / (1 - p))`. 0 means "no idea" (p = 0.5). With log-odds, new
evidence is simply added; with probabilities you would have to multiply and normalise. The value is
limited to ±4, so that the map can still change its mind.

`cells_on_line` finds the cells under a beam with Bresenham's algorithm, which needs only whole
numbers.

Two details that are easy to get wrong:
- A beam that hits nothing (`infinity`) still proves that the way is free. A lost beam (`NaN`) proves
  nothing. ROS uses the same convention.
- Beams at a flat angle to a wall pass through cells that other beams hit. So in one scan "hit" wins
  over "passed through".

### The distance field (`distance_field.cpp`)

For each cell: how far is the nearest obstacle? It works like a fire that starts in all occupied cells
at once and spreads. Each cell remembers which obstacle its fire came from, so the result is a straight
distance. The scan matcher and the planner both use it.

### Position estimation (`slam.cpp`)

**Predict:** take the last pose and add the motion that the wheels report.

**Correct:** put the laser points into the map at the predicted pose. If the pose is right, the points
lie on mapped walls. If not, try small steps in x, y and angle, keep the best, repeat, then halve the
step size. This is *hill climbing*, and the whole method is called *scan matching*. The score of a pose
is the average of `exp(-d² / 2σ²)`, where `d` is each point's distance to the nearest mapped wall. A
small penalty stops the pose from moving far from the wheel prediction.

**Map:** add the scan at the corrected pose, but only after the robot moved 10 cm or turned about 6°.

Doing position and map together is called **SLAM** (simultaneous localization and mapping). This is a
simple version: it never goes back to repair old mistakes, as "loop closure" would.

### The planner (`planner.cpp`)

A* searches the grid for the cheapest path. It always continues with the cell that has the lowest
`cost so far + estimated cost to the goal`. The estimate is the length of the path if there were no
obstacles, moving in 8 directions. It is never too high, and that is why A* finds the cheapest path.

Cost of a cell:
- closer than 27 cm to an obstacle: forbidden (the robot's radius is 20 cm),
- 27 to 50 cm: allowed but expensive, so the robot prefers the middle of a doorway,
- unknown: a little more expensive than free.

**Unknown cells count as passable.** This is the *optimistic* choice: the robot heads for the goal
and plans again every second as the map grows. The price is that it can walk into a dead end first.

On a grid you can only turn by 45°, so paths zigzag. `straighten` replaces a part of the path with a
straight line when the line does not cost more.

### The path follower (`path_follower.cpp`)

**Pure pursuit:** pick the point 45 cm ahead on the path and drive the arc that goes through it. If the
point is at distance `L` and angle `α` from the robot's heading, the arc's curvature is
`2 · sin(α) / L`. Turn rate = speed × curvature. If the point is more than about 52° to the side, the
robot turns on the spot first.

A short lookahead follows closely but wobbles. A long one is smooth but cuts corners.

### Obstacle avoidance (`obstacle_avoidance.cpp`)

The last check before the motors. It simulates the next 1.2 s of the command. If the robot would come
closer than 24 cm to a laser point, it tries slower and more curved commands and takes the safe one
closest to the original. If nothing works it backs off, or turns on the spot.

It uses **only the newest scan**, not the map or the estimated position. So it still protects the robot
when those are wrong.

## The ROS 2 part

| Node | Gets | Sends |
|---|---|---|
| `simulator` | `/cmd_vel`, `/goal_reached` | `/scan`, `/odom`, `/goal_pose`, `/ground_truth_pose`, `/result` |
| `slam` | `/scan`, `/odom` | `/estimated_pose`, `/map`, TF `map → odom` |
| `planner` | `/map`, `/estimated_pose`, `/goal_pose` | `/path`, `/goal_reached` |
| `controller` | `/path`, `/estimated_pose`, `/scan`, `/goal_reached` | `/cmd_vel` |

- The nodes hold no algorithms. They only translate messages and call the library.
- No navigation node listens to `/ground_truth_pose`. It exists only to judge the result.
- `slam` needs the scan and the wheel pose from the **same** moment, so it uses a `TimeSynchronizer`.
- `/map`, `/path` and `/goal_reached` are "latched" (`transient_local`): a node that starts late still
  gets the last message.
- The frames follow the ROS standard: `odom → base_link` is smooth but drifts, `map → odom` holds the
  correction.
