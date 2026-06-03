# Gazebo GUI And RViz Marker Fix Report

## Test Time

2026-06-02 15:03-15:11 CST

## Problem Summary

- Planner is working. Logs repeatedly contain:

```text
GAZEBO_SMOKE_TEST_PASS
GOAL_PATH_FOUND frontiers=310 clusters=1 path_points=10 expanded_nodes=10
```

- RViz can open in the user's desktop session and reports OpenGL 4.6.
- The Gazebo+RViz launch was loading `frontier_explorer_minimal.rviz`, which only contained TF, paths, and poses. That explains why `/frontier_markers` and `/planner_debug_markers` were missing from the RViz Displays panel.
- `gzclient` failure had a concrete environment-side cause in Codex tests when launched directly:

```text
boost::filesystem::create_directory: Read-only file system: "/home/nuaa/.gazebo/client-11348"
```

After setting `HOME=/home/nuaa/ZHY/3DPlanner`, that read-only failure disappeared. In Codex, Gazebo GUI still reports GLX BadValue, but the user's desktop RViz already has working OpenGL 4.6, so final GUI testing should be done from the normal desktop terminal.

## Fixes

Added full RViz config:

```text
rviz/frontier_explorer_full.rviz
```

It contains:

```text
TF
Odometry: /odom
MarkerArray: /frontier_markers
MarkerArray: /planner_debug_markers
Path: /global_path
Path: /smoothed_path
Pose: /exploration_goal
Pose: /way_point
Fixed Frame: map
```

Updated launch files to load the full config:

```text
launch/smoke_test_with_rviz.launch.py
launch/gazebo_frontier_smoke.launch.py
```

Added local Gazebo world with no model database dependency:

```text
worlds/frontier_test_with_uav_local.world
```

This world uses only SDF primitives:

```text
local directional light
local box ground
box corridor obstacles
box/cylinder UAV model
```

Added separated execution helpers:

```text
scripts/run_gazebo_world_only.sh
scripts/run_gazebo_frontier_gui_standalone.sh
scripts/run_planner_sim_inputs_only.sh
launch/planner_sim_inputs_only.launch.py
```

Updated Gazebo scripts to use:

```text
world_variant:=local_with_uav
spawn_uav:=false
HOME=/home/nuaa/ZHY/3DPlanner
GAZEBO_MASTER_URI=http://127.0.0.1:11348
```

## Verification

Build passed:

```text
colcon build --symlink-install --event-handlers console_direct+
Summary: 1 package finished
```

Original smoke test passed:

```text
SMOKE_TEST_PASS
GOAL_PATH_FOUND frontiers=239 clusters=1 path_points=8 expanded_nodes=8
```

Gazebo headless with local world passed:

```text
Connected to gazebo master @ http://127.0.0.1:11348
GAZEBO_SMOKE_TEST_PASS
GOAL_PATH_FOUND frontiers=310 clusters=1 path_points=10 expanded_nodes=10
```

Marker topics exist while the planner simulation inputs are running:

```text
/frontier_markers: visualization_msgs/msg/MarkerArray, Publisher count: 1
/planner_debug_markers: visualization_msgs/msg/MarkerArray, Publisher count: 1
/global_path: nav_msgs/msg/Path, Publisher count: 1
/smoothed_path: nav_msgs/msg/Path, Publisher count: 1
```

RViz full config is installed:

```text
/home/nuaa/ZHY/3DPlanner/install/uav_frontier_exploration_3d_ros2/share/uav_frontier_exploration_3d_ros2/rviz/frontier_explorer_full.rviz
```

Gazebo GUI direct Codex test with writable HOME no longer fails on `.gazebo` write permissions. It still reports GLX BadValue in the Codex session. Use the normal Ubuntu desktop terminal for final Gazebo GUI confirmation.

## Final Commands

Algorithm only:

```bash
/home/nuaa/ZHY/3DPlanner/src/uav_frontier_exploration_3d_ros2/scripts/run_smoke_test.sh
```

Gazebo world only:

```bash
/home/nuaa/ZHY/3DPlanner/src/uav_frontier_exploration_3d_ros2/scripts/run_gazebo_world_only.sh
```

Planner simulated inputs only:

```bash
/home/nuaa/ZHY/3DPlanner/src/uav_frontier_exploration_3d_ros2/scripts/run_planner_sim_inputs_only.sh
```

Gazebo GUI + planner:

```bash
/home/nuaa/ZHY/3DPlanner/src/uav_frontier_exploration_3d_ros2/scripts/run_gazebo_frontier_gui.sh
```

Gazebo + RViz:

```bash
/home/nuaa/ZHY/3DPlanner/src/uav_frontier_exploration_3d_ros2/scripts/run_gazebo_frontier_with_rviz.sh
```

RViz only:

```bash
rviz2 -d /home/nuaa/ZHY/3DPlanner/install/uav_frontier_exploration_3d_ros2/share/uav_frontier_exploration_3d_ros2/rviz/frontier_explorer_full.rviz
```
