# Gazebo Model-Level Follow-Path Demo Report

Test time: 2026-06-02 16:57 CST

## Stage Goal

Upgrade the previous RViz-level follow-path demo into a Gazebo model-level demo:

```text
planner -> /smoothed_path
  -> path_following_uav_simulator
  -> /odom + /simulated_uav_pose + /simulated_uav_marker + /uav_trail
  -> Gazebo simple_uav model pose sync
  -> /gazebo_model_pose + /gazebo_model_path
```

Planner core algorithms were not modified.

## Gazebo ROS Interface Check

Runtime query found these relevant Gazebo Classic ROS2 interfaces:

```text
/delete_entity
/get_entity_state
/get_model_list
/set_entity_state
/spawn_entity
/model_states
/link_states
```

`gazebo_msgs/srv/SetModelState` and `gazebo_msgs/msg/ModelState` are available in the interface package, but the interface output says they are deprecated and should use EntityState. The final synchronization method does not depend on `/gazebo/set_model_state`; it uses a Gazebo WorldPlugin because that directly confirms model pose from Gazebo physics state.

## Sync Method

Gazebo model-level synchronization is implemented by:

```text
src/gazebo_model_pose_sync_plugin.cpp
```

The plugin is loaded from:

```text
worlds/frontier_test_with_uav_local.world
```

It:

1. Creates ROS node `gazebo_model_pose_sync`.
2. Subscribes `/simulated_uav_pose`.
3. Finds Gazebo model `simple_uav` with `world_->ModelByName("simple_uav")`.
4. Updates the actual Gazebo model with `model_->SetWorldPose(...)`.
5. Publishes confirmed Gazebo model state:

```text
/gazebo_model_pose        geometry_msgs/msg/PoseStamped
/gazebo_model_path        nav_msgs/msg/Path
/gazebo_model_sync_status std_msgs/msg/String
```

Observed runtime logs:

```text
GAZEBO_MODEL_SYNC_READY model_name=simple_uav method=ModelPlugin::SetWorldPose
GAZEBO_MODEL_MOVED model_name=simple_uav x=2.06 y=-0.16 z=1.16 distance=2.08
GAZEBO_MODEL_MOVED model_name=simple_uav x=3.13 y=-0.24 z=1.24 distance=3.15
```

## Added And Updated Nodes

```text
path_following_uav_simulator
gazebo_model_pose_sync_plugin
gazebo_model_pose_sync
gazebo_follow_path_monitor
```

`gazebo_model_pose_sync` executable remains as a service-client fallback, but the active and verified method is the WorldPlugin loaded by the local Gazebo world.

## Follow-Path Mode Topics

```text
/odom                    nav_msgs/msg/Odometry
/simulated_uav_pose      geometry_msgs/msg/PoseStamped
/simulated_uav_marker    visualization_msgs/msg/Marker
/uav_trail               nav_msgs/msg/Path
/gazebo_model_pose       geometry_msgs/msg/PoseStamped
/gazebo_model_path       nav_msgs/msg/Path
/global_path             nav_msgs/msg/Path
/smoothed_path           nav_msgs/msg/Path
/way_point               geometry_msgs/msg/PoseStamped
/frontier_markers        visualization_msgs/msg/MarkerArray
/planner_debug_markers   visualization_msgs/msg/MarkerArray
```

In follow-path mode, `/odom` is published by `path_following_uav_simulator`; `fake_odom_publisher` is not launched.

## Verification Results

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

Gazebo model-level follow-path headless:

```text
GAZEBO_MODEL_SYNC_READY model_name=simple_uav method=ModelPlugin::SetWorldPose
FOLLOW_CHECK ... trail_points=81 ... simulated_moved=2.00 ... gazebo_model_path_points=81 gazebo_model_samples=4243 gazebo_model_distance=2.00 odom_model_error=0.000 sim_pose_model_error=0.000 ...
GAZEBO_FOLLOW_PATH_TEST_PASS
GAZEBO_MODEL_MOVED model_name=simple_uav x=3.13 y=-0.24 z=1.24 distance=3.15
```

PASS criteria now require Gazebo model movement. RViz marker-only movement is not sufficient.

Plot export:

```text
EXPORT_GAZEBO_FOLLOW_PATH_PLOT_PASS
```

Generated files:

```text
reports/gazebo_global_path.csv
reports/gazebo_smoothed_path.csv
reports/gazebo_uav_trail.csv
reports/gazebo_model_path.csv
reports/gazebo_follow_path_summary.json
reports/gazebo_follow_path_plot.png
reports/gazebo_model_path_plot.png
```

Export summary:

```text
global_path_points=8
smoothed_path_points=4
uav_trail_points=30
gazebo_model_path_points=30
last_trail_pose == last_gazebo_model_pose
```

## RViz Visualization

Use:

```text
rviz/frontier_explorer_simulation.rviz
```

Displays included:

```text
TF
Odometry: /odom
Marker: /simulated_uav_marker
Path: /uav_trail
Pose: /gazebo_model_pose
Path: /gazebo_model_path
MarkerArray: /frontier_markers
MarkerArray: /planner_debug_markers
Path: /global_path
Path: /smoothed_path
Pose: /exploration_goal
Pose: /way_point
Fixed Frame: map
```

## Headless Environment Note

In the Codex sandbox, headless Gazebo logs:

```text
Can't open display
Rendering will be disabled
```

The headless scripts intentionally set:

```bash
export LIBGL_ALWAYS_SOFTWARE=1
unset DISPLAY
```

This affects only headless verification. GUI and RViz scripts should be run from a normal Ubuntu desktop terminal.

## Final Commands

Only verify the original algorithm smoke test:

```bash
/home/nuaa/ZHY/3DPlanner/src/uav_frontier_exploration_3d_ros2/scripts/run_smoke_test.sh
```

Run Gazebo planner smoke:

```bash
/home/nuaa/ZHY/3DPlanner/src/uav_frontier_exploration_3d_ros2/scripts/run_gazebo_frontier_headless.sh
```

Run Gazebo model-level follow-path headless:

```bash
/home/nuaa/ZHY/3DPlanner/src/uav_frontier_exploration_3d_ros2/scripts/run_gazebo_follow_path_headless.sh
```

Run Gazebo model-level follow-path with RViz from a normal desktop terminal:

```bash
/home/nuaa/ZHY/3DPlanner/src/uav_frontier_exploration_3d_ros2/scripts/run_gazebo_follow_path_with_rviz.sh
```

Export follow-path plot:

```bash
/home/nuaa/ZHY/3DPlanner/src/uav_frontier_exploration_3d_ros2/scripts/export_gazebo_follow_path_plot.py
```

Connect real mapping/localization by publishing:

```text
/odom             nav_msgs/msg/Odometry, frame_id=map, child_frame_id=base_link
/octomap_binary   octomap_msgs/msg/Octomap, frame_id=map
```
