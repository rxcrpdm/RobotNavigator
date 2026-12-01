# RobotNavigator

# A* Navigation for a Mobile Robot in ROS 2

A lightweight ROS 2 framework that lets a simulated differential-drive robot navigate a 2-D occupancy grid using the A* search algorithm. It accompanies the paper *Autonomous Mobile Robot Navigation in a 2-D Grid Environment Based on A\* Path Planning Algorithm* by Riddhiman Acharya (University of Missouri, Columbia).

## Overview

The project is an implementation and integration study, not a new planning algorithm. Its goal is a transparent, reproducible reference for understanding how discrete graph-based planning connects to robot motion. The system uses only three custom Python nodes and standard ROS 2 message types, so each part is easy to test, inspect, and extend.

## Architecture

```
Occupancy Grid → A* Planner → Planned Path → Robot Controller → Velocity Commands
```

| Node | Role |
|------|------|
| `map_publisher` | Builds and publishes the predefined occupancy grid |
| `astar_planner` | Runs A*, reconstructs the path, converts cells to world-frame poses |
| `robot_controller` | Tracks waypoints and integrates the simulated robot's kinematics |

| Topic | Message type | Purpose |
|-------|--------------|---------|
| `/map` | `nav_msgs/OccupancyGrid` | Environment representation |
| `/planned_path` | `nav_msgs/Path` | Waypoint sequence |
| `/cmd_vel` | `geometry_msgs/Twist` | Linear and angular velocity |
| `/robot_pose` | `geometry_msgs/Pose2D` | Simulated robot pose |

Start and goal positions are supplied as planner node parameters. Visualization of the map, path, and robot pose is done in RViz2.

## Path Planning

- **Grid:** binary map (0 = free, 1 = occupied) with four-connected movement and uniform step cost of 1.
- **Evaluation function:** `f(n) = g(n) + h(n)`.
- **Heuristic:** Manhattan distance, which is both admissible and consistent for this setup, so the returned path is minimum-cost.
- **Data structures:** a `heapq` priority queue, closed set, parent map, and cost map.
- **Coordinates:** world-to-grid conversion uses the map resolution and origin; cells are serialized in row-major order (`k = jW + i`).
- **Failure case:** if the open set empties before the goal is reached, no feasible path is reported.

## Motion Control

A proportional waypoint-following controller computes distance and heading error to the active waypoint:

- `v = min(v_max, k_v · d) · max(0, cos e_θ)`
- `ω = clip(k_ω · e_θ, −ω_max, ω_max)`

The robot advances to the next waypoint once within an acceptance radius. The suggested update rate is 20 Hz (Δt = 0.05 s), a proposed simulation setting rather than a measured result. Robot state follows standard unicycle kinematics.

## Evaluation Approach

The paper proposes deterministic synthetic grids of varying size, comparing A* against Dijkstra's algorithm on path length and node expansions. Maps are fully known and binary, which keeps uncertainty out of the comparison.

## Complexity

With a binary heap, A* runs in O(V log V) on a four-connected grid, with O(V) memory. Actual effort depends on obstacle layout, grid size, and start–goal relationship.

## Limitations

- The robot is treated as a point; obstacle inflation by robot radius is described but not used in the basic benchmark.
- A* plans over discrete cells and ignores velocity, acceleration, and turning constraints.
- The proportional controller does not guarantee collision avoidance or robustness to localization error.
- Only static obstacles and four-connected movement are considered.
- Paths contain sharp right-angle turns.

## Future Directions

Possible extensions include eight-connected motion, obstacle inflation, local planners such as the Dynamic Window Approach, dynamic environments, and physical robot deployment with real odometry.

## Key References

1. Hart, Nilsson, Raphael, "A formal basis for the heuristic determination of minimum cost paths," *IEEE Trans. SSC*, 1968.
2. Dijkstra, "A note on two problems in connexion with graphs," *Numerische Mathematik*, 1959.
3. LaValle, *Planning Algorithms*, Cambridge Univ. Press, 2006.
4. Fox, Burgard, Thrun, "The dynamic window approach to collision avoidance," *IEEE RAM*, 1997.
