# Gazebo RViz Simulation Guide

## Simulation Chain

The default Gazebo validation launch keeps the stable smoke-test input chain:

```text
Gazebo Classic frontier_test.world
simple_uav model
fake_odom_publisher -> /odom
simulated_octomap_publisher -> /octomap_binary
frontier_explorer_node
  -> /exploration_goal
  -> /global_path
  -> /smoothed_path
  -> /way_point
```

The current stage does not use a real flight controller or Gazebo odometry plugin. `/odom` is still supplied by the existing `fake_odom_publisher`; `/octomap_binary` is supplied by the new Gazebo-world-aligned `simulated_octomap_publisher`.

The follow-path demo adds a visualization-level UAV motion chain:

```text
Gazebo local world + embedded simple_uav
simulated_octomap_publisher -> /octomap_binary
path_following_uav_simulator -> /odom + /simulated_uav_pose + /simulated_uav_marker + /uav_trail
frontier_explorer_node -> /global_path + /smoothed_path + /way_point
path_following_uav_simulator follows /smoothed_path and keeps publishing /odom
RViz shows the moving UAV marker and trail
```

In follow-path mode, do not also start `fake_odom_publisher`; `/odom` is intentionally published by `path_following_uav_simulator`.

## Added Files

```text
launch/gazebo_frontier_smoke.launch.py
launch/smoke_test_with_minimal_rviz.launch.py
rviz/frontier_explorer_minimal.rviz
scripts/run_smoke_test_with_rviz_desktop.sh
scripts/run_gazebo_frontier_headless.sh
scripts/run_gazebo_frontier_gui.sh
scripts/run_gazebo_frontier_with_rviz.sh
scripts/run_gazebo_follow_path_headless.sh
scripts/run_gazebo_follow_path_gui.sh
scripts/run_gazebo_follow_path_with_rviz.sh
scripts/export_gazebo_follow_path_plot.py
src/simulated_octomap_publisher.cpp
src/path_following_uav_simulator.cpp
src/gazebo_follow_path_monitor.cpp
worlds/frontier_test.world
worlds/frontier_test_with_uav_local.world
urdf/simple_uav.urdf.xacro
models/README.md
```

## Verified Results

Build:

```text
colcon build --symlink-install --event-handlers console_direct+
Summary: 1 package finished
```

Original smoke test:

```text
SMOKE_TEST_PASS
GOAL_PATH_FOUND frontiers=239 clusters=1 path_points=8 expanded_nodes=8
```

Gazebo headless smoke:

```text
GAZEBO_SMOKE_TEST_PASS
GOAL_PATH_FOUND frontiers=310 clusters=1 path_points=10 expanded_nodes=10
```

Gazebo follow-path headless:

```text
GAZEBO_FOLLOW_PATH_TEST_PASS
GOAL_PATH_FOUND frontiers=310 clusters=1 path_points=10 expanded_nodes=10
FOLLOW_CHECK ... trail_points=20 ... moved=0.48
```

The current follow-path implementation moves RViz visualization topics. The embedded Gazebo `simple_uav` model is not dynamically synchronized because the checked Gazebo ROS services only exposed parameter services, not a reliable model/entity pose setter.

## Run Commands

Use a normal Ubuntu desktop terminal for Gazebo GUI and RViz.

Algorithm smoke test:

```bash
/home/nuaa/ZHY/3DPlanner/src/uav_frontier_exploration_3d_ros2/scripts/run_smoke_test.sh
```

Gazebo headless:

```bash
/home/nuaa/ZHY/3DPlanner/src/uav_frontier_exploration_3d_ros2/scripts/run_gazebo_frontier_headless.sh
```

Gazebo GUI:

```bash
/home/nuaa/ZHY/3DPlanner/src/uav_frontier_exploration_3d_ros2/scripts/run_gazebo_frontier_gui.sh
```

Gazebo + RViz:

```bash
/home/nuaa/ZHY/3DPlanner/src/uav_frontier_exploration_3d_ros2/scripts/run_gazebo_frontier_with_rviz.sh
```

Gazebo follow-path headless:

```bash
/home/nuaa/ZHY/3DPlanner/src/uav_frontier_exploration_3d_ros2/scripts/run_gazebo_follow_path_headless.sh
```

Gazebo follow-path GUI:

```bash
/home/nuaa/ZHY/3DPlanner/src/uav_frontier_exploration_3d_ros2/scripts/run_gazebo_follow_path_gui.sh
```

Gazebo follow-path + RViz:

```bash
/home/nuaa/ZHY/3DPlanner/src/uav_frontier_exploration_3d_ros2/scripts/run_gazebo_follow_path_with_rviz.sh
```

Desktop RViz fake-topic smoke:

```bash
/home/nuaa/ZHY/3DPlanner/src/uav_frontier_exploration_3d_ros2/scripts/run_smoke_test_with_rviz_desktop.sh
```

Headless plot export:

```bash
cd /home/nuaa/ZHY/3DPlanner
source /opt/ros/humble/setup.bash
source install/setup.bash
export ROS_LOG_DIR=/home/nuaa/ZHY/3DPlanner/logs/ros
/home/nuaa/ZHY/3DPlanner/src/uav_frontier_exploration_3d_ros2/scripts/export_smoke_test_plot.py
```

Follow-path plot export:

```bash
cd /home/nuaa/ZHY/3DPlanner
source /opt/ros/humble/setup.bash
source install/setup.bash
export ROS_LOG_DIR=/home/nuaa/ZHY/3DPlanner/logs/ros
/home/nuaa/ZHY/3DPlanner/src/uav_frontier_exploration_3d_ros2/scripts/export_gazebo_follow_path_plot.py
```

Outputs:

```text
reports/gazebo_global_path.csv
reports/gazebo_smoothed_path.csv
reports/gazebo_uav_trail.csv
reports/gazebo_follow_path_summary.json
reports/gazebo_follow_path_plot.png
```

## RViz Displays

Fixed Frame:

```text
map
```

Recommended displays:

```text
TF
MarkerArray: /frontier_markers
MarkerArray: /planner_debug_markers
Marker: /simulated_uav_marker
Path: /global_path
Path: /smoothed_path
Path: /uav_trail
Pose: /exploration_goal
Pose: /way_point
Odometry: /odom
```

## Next Stage For Real Mapping

Replace the simulated inputs with real mapping/localization topics:

```text
/odom              nav_msgs/msg/Odometry, frame_id=map, child_frame_id=base_link
/octomap_binary    octomap_msgs/msg/Octomap, frame_id=map
```

Then run:

```bash
/home/nuaa/ZHY/3DPlanner/src/uav_frontier_exploration_3d_ros2/scripts/run_planner_only.sh
```

## Multi-cycle Exploration Loop

The exploration loop uses a dynamic simulated mapper instead of one complete fake OctoMap. It starts with partial known space, reveals cells around the moving UAV, republishes `/octomap_binary`, and lets the planner/manager/path follower continue through multiple cycles.

Headless validation:

```bash
/home/nuaa/ZHY/3DPlanner/src/uav_frontier_exploration_3d_ros2/scripts/run_exploration_loop_headless.sh
```

Desktop Gazebo + RViz visualization:

```bash
/home/nuaa/ZHY/3DPlanner/src/uav_frontier_exploration_3d_ros2/scripts/run_exploration_loop_with_rviz.sh
```

RViz config:

```text
rviz/frontier_explorer_exploration_loop.rviz
```

Additional topics:

```text
/observed_map_markers
/exploration_coverage_markers
/exploration_metrics
/exploration_state
/exploration_summary
```

The current manager includes a coverage sweep fallback when the simplified frontier pipeline keeps returning an already reached one-point path. The next step toward a higher coverage target is to add ray-cast sensor modeling and stronger reached-frontier blacklisting before replacing simulated `/odom` and `/octomap_binary` with real localization and mapping.

## Large Exploration Scene

The large scene is intended for visual validation of unknown-environment exploration. It uses:

```text
world_variant:=large
map_variant:=large
coverage_target:=0.90
sensor_range:=4.0
```

Large world:

```text
worlds/frontier_large_exploration.world
```

Large RViz config:

```text
rviz/frontier_explorer_large_exploration.rviz
```

Headless validation:

```bash
/home/nuaa/ZHY/3DPlanner/src/uav_frontier_exploration_3d_ros2/scripts/run_exploration_loop_large_headless.sh
```

Desktop Gazebo + RViz visualization:

```bash
/home/nuaa/ZHY/3DPlanner/src/uav_frontier_exploration_3d_ros2/scripts/run_exploration_loop_large_with_rviz.sh
```

The Gazebo `simple_uav` is enlarged and colored red/blue/yellow/green in the large world. In RViz, inspect `/simulated_uav_marker`, `/uav_trail`, `/observed_map_markers`, `/exploration_coverage_markers`, `/frontier_markers`, `/global_path`, and `/smoothed_path`.
