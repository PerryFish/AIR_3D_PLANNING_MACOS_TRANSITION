# Large Exploration Scene Report

## Goal

The previous small exploration loop is a quick regression test. It proves the closed loop works, but the world is too small: coverage can complete around 0.79 with only a few goals and a short UAV trail. This stage adds a larger Gazebo/RViz validation scene for unknown-environment frontier exploration.

## Added Scene

- World: `src/uav_frontier_exploration_3d_ros2/worlds/frontier_large_exploration.world`
- Size: approximately 32 m x 20 m, with ground size 33 m x 21 m.
- World type: local SDF primitives only; no Gazebo model database dependency.
- Layout: outer walls, corridor-like partitions, turns, pillars, side lanes, and dead-end style regions.
- Initial UAV pose: near the entrance at x=0, y=0, z around 1.2 m.

## UAV Visibility

The earlier small-world UAV was hard to see because the model was compact and the camera view was not framed for a larger scene. The large world makes `simple_uav` visually obvious:

- body size: 0.8 x 0.8 x 0.3 m
- bright red main body
- blue nose sphere
- yellow vertical mast
- green top beacon
- Gazebo GUI camera configured to view the UAV and a wide section of the environment at startup

## Dynamic Mapper

`simulated_exploration_mapper` now supports:

```text
map_variant:=small
map_variant:=large
```

For `map_variant:=large`, the mapper builds a ground-truth occupancy map aligned with the large world:

- bounds: x=-1..31 m, y=-10..10 m, z=0.6..2.0 m
- default resolution: 0.3 m
- observed cells are revealed dynamically from UAV odometry
- default large sensor range: 4.0 m
- observed/coverage markers use stronger alpha for RViz visibility

## Large Exploration Manager Behavior

The large scene uses a coverage sweep fallback after planner/frontier output is exhausted or repeatedly local. The sweep is a boustrophedon route through the center, upper side, and lower side of the 32 m x 20 m area. In large mode, the path follower keeps its active path until it is nearly complete so local planner paths do not pull the UAV back before the sweep reaches new areas.

## RViz

Large RViz config:

```text
src/uav_frontier_exploration_3d_ros2/rviz/frontier_explorer_large_exploration.rviz
```

It displays:

```text
/odom
/simulated_uav_marker
/uav_trail
/gazebo_model_path
/global_path
/smoothed_path
/exploration_goal
/way_point
/frontier_markers
/planner_debug_markers
/observed_map_markers
/exploration_coverage_markers
```

## How To View

Run from a normal Ubuntu desktop terminal:

```bash
cd /home/nuaa/ZHY/3DPlanner
source /opt/ros/humble/setup.bash
source install/setup.bash
src/uav_frontier_exploration_3d_ros2/scripts/run_exploration_loop_large_with_rviz.sh
```

In Gazebo, look for the red/blue/yellow/green `simple_uav` model. In RViz, use `/simulated_uav_marker`, `/uav_trail`, `/observed_map_markers`, and `/exploration_coverage_markers` to inspect exploration progress.

