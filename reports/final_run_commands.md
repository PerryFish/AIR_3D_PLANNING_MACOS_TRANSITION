# Final Run Commands

## Current Model-Level Follow-Path Result

The Gazebo follow-path demo now moves the actual Gazebo `simple_uav` model, not only the RViz marker. The verified sync path is:

```text
/smoothed_path
  -> path_following_uav_simulator
  -> /odom + /simulated_uav_pose + /simulated_uav_marker + /uav_trail
  -> Gazebo WorldPlugin gazebo_model_pose_sync
  -> simple_uav SetWorldPose
  -> /gazebo_model_pose + /gazebo_model_path
```

The runtime Gazebo ROS2 interfaces include `/set_entity_state`, `/get_entity_state`, `/model_states`, and `/link_states`; `SetModelState` is deprecated in Humble Gazebo Classic. The active sync method is the package WorldPlugin using `ModelByName("simple_uav")` and `SetWorldPose`.

Verified headless output included:

```text
GAZEBO_MODEL_SYNC_READY model_name=simple_uav method=ModelPlugin::SetWorldPose
GAZEBO_MODEL_MOVED model_name=simple_uav x=3.13 y=-0.24 z=1.24 distance=3.15
FOLLOW_CHECK ... trail_points=81 ... simulated_moved=2.00 ... gazebo_model_distance=2.00 odom_model_error=0.000 sim_pose_model_error=0.000 ...
GAZEBO_FOLLOW_PATH_TEST_PASS
```

## A. Load Environment

```bash
cd /home/nuaa/ZHY/3DPlanner
source /opt/ros/humble/setup.bash
source install/setup.bash
export ROS_LOG_DIR=/home/nuaa/ZHY/3DPlanner/logs/ros
```

## A1. Cleanup

Run this before Gazebo/RViz tests when reusing a terminal:

```bash
/home/nuaa/ZHY/3DPlanner/src/uav_frontier_exploration_3d_ros2/scripts/cleanup_gazebo.sh
```

## A2. Multi-Cycle Exploration Loop

Headless validation. This is expected to print `EXPLORATION_LOOP_TEST_PASS` and exit automatically:

```bash
cd /home/nuaa/ZHY/3DPlanner
source /opt/ros/humble/setup.bash
source install/setup.bash
export ROS_LOG_DIR=/home/nuaa/ZHY/3DPlanner/logs/ros
src/uav_frontier_exploration_3d_ros2/scripts/run_exploration_loop_headless.sh
```

GUI/RViz viewing. This uses `auto_exit:=false`; Gazebo/RViz remain open after monitor completion until Ctrl+C:

```bash
cd /home/nuaa/ZHY/3DPlanner
source /opt/ros/humble/setup.bash
source install/setup.bash
export ROS_LOG_DIR=/home/nuaa/ZHY/3DPlanner/logs/ros
src/uav_frontier_exploration_3d_ros2/scripts/run_exploration_loop_with_rviz.sh
```

## B. Build

```bash
cd /home/nuaa/ZHY/3DPlanner
source /opt/ros/humble/setup.bash
colcon build --symlink-install --event-handlers console_direct+
```

## C. Headless Smoke Test

```bash
cd /home/nuaa/ZHY/3DPlanner
source /opt/ros/humble/setup.bash
source install/setup.bash
export ROS_LOG_DIR=/home/nuaa/ZHY/3DPlanner/logs/ros
timeout 12 ros2 launch uav_frontier_exploration_3d_ros2 smoke_test_frontier_explorer.launch.py
```

Script:

```bash
/home/nuaa/ZHY/3DPlanner/src/uav_frontier_exploration_3d_ros2/scripts/run_smoke_test.sh
```

## D. RViz Smoke Test

```bash
cd /home/nuaa/ZHY/3DPlanner
source /opt/ros/humble/setup.bash
source install/setup.bash
export ROS_LOG_DIR=/home/nuaa/ZHY/3DPlanner/logs/ros
ros2 launch uav_frontier_exploration_3d_ros2 smoke_test_with_rviz.launch.py
```

Script:

```bash
/home/nuaa/ZHY/3DPlanner/src/uav_frontier_exploration_3d_ros2/scripts/run_smoke_test_with_rviz.sh
```

## D1. RViz GLX Repair Attempts

```bash
cd /home/nuaa/ZHY/3DPlanner
source /opt/ros/humble/setup.bash
source install/setup.bash
export ROS_LOG_DIR=/home/nuaa/ZHY/3DPlanner/logs/ros
rviz2
```

```bash
export ROS_LOG_DIR=/home/nuaa/ZHY/3DPlanner/logs/ros
export LIBGL_ALWAYS_SOFTWARE=1
rviz2
```

```bash
export ROS_LOG_DIR=/home/nuaa/ZHY/3DPlanner/logs/ros
export QT_QPA_PLATFORM=xcb
export QT_XCB_GL_INTEGRATION=none
export LIBGL_ALWAYS_SOFTWARE=1
rviz2
```

```bash
export ROS_LOG_DIR=/home/nuaa/ZHY/3DPlanner/logs/ros
export QT_X11_NO_MITSHM=1
export QT_QPA_PLATFORM=xcb
export QT_XCB_GL_INTEGRATION=none
export LIBGL_ALWAYS_SOFTWARE=1
rviz2
```

```bash
export ROS_LOG_DIR=/home/nuaa/ZHY/3DPlanner/logs/ros
export MESA_LOADER_DRIVER_OVERRIDE=llvmpipe
export LIBGL_ALWAYS_SOFTWARE=1
export QT_QPA_PLATFORM=xcb
rviz2
```

Earlier Codex-sandbox checks saw `Unable to create glx context`, but this does not describe the normal Ubuntu desktop terminal. The current desktop-side observation is that RViz can open and reports OpenGL 4.6. Use the GUI/RViz commands from a normal desktop terminal.

## D2. Headless Plot Export

Use this when RViz cannot open:

```bash
cd /home/nuaa/ZHY/3DPlanner
source /opt/ros/humble/setup.bash
source install/setup.bash
export ROS_LOG_DIR=/home/nuaa/ZHY/3DPlanner/logs/ros
/home/nuaa/ZHY/3DPlanner/src/uav_frontier_exploration_3d_ros2/scripts/export_smoke_test_plot.py
```

Outputs:

```text
/home/nuaa/ZHY/3DPlanner/reports/global_path.csv
/home/nuaa/ZHY/3DPlanner/reports/smoothed_path.csv
/home/nuaa/ZHY/3DPlanner/reports/waypoint.csv
/home/nuaa/ZHY/3DPlanner/reports/exploration_goal.csv
/home/nuaa/ZHY/3DPlanner/reports/planner_path_summary.json
/home/nuaa/ZHY/3DPlanner/reports/planner_path_summary.yaml
/home/nuaa/ZHY/3DPlanner/reports/planner_path_plot.png
```

## D2b. Gazebo Follow-Path Plot Export

Use this to export the moving UAV trail without RViz:

```bash
cd /home/nuaa/ZHY/3DPlanner
source /opt/ros/humble/setup.bash
source install/setup.bash
export ROS_LOG_DIR=/home/nuaa/ZHY/3DPlanner/logs/ros
/home/nuaa/ZHY/3DPlanner/src/uav_frontier_exploration_3d_ros2/scripts/export_gazebo_follow_path_plot.py
```

Outputs:

```text
/home/nuaa/ZHY/3DPlanner/reports/gazebo_global_path.csv
/home/nuaa/ZHY/3DPlanner/reports/gazebo_smoothed_path.csv
/home/nuaa/ZHY/3DPlanner/reports/gazebo_uav_trail.csv
/home/nuaa/ZHY/3DPlanner/reports/gazebo_model_path.csv
/home/nuaa/ZHY/3DPlanner/reports/gazebo_follow_path_summary.json
/home/nuaa/ZHY/3DPlanner/reports/gazebo_follow_path_plot.png
/home/nuaa/ZHY/3DPlanner/reports/gazebo_model_path_plot.png
```

## D3. Rosbag2 Record And Replay

Record:

```bash
cd /home/nuaa/ZHY/3DPlanner
source /opt/ros/humble/setup.bash
source install/setup.bash
mkdir -p /home/nuaa/ZHY/3DPlanner/reports/bags
ros2 bag record \
  -o /home/nuaa/ZHY/3DPlanner/reports/bags/uav_frontier_smoke \
  /odom \
  /octomap_binary \
  /planner_status \
  /exploration_goal \
  /global_path \
  /smoothed_path \
  /way_point \
  /frontier_markers \
  /planner_debug_markers
```

Replay on another Ubuntu 22.04 + ROS2 Humble machine with working OpenGL:

```bash
source /opt/ros/humble/setup.bash
ros2 bag play <bag_dir>
rviz2 -d /home/nuaa/ZHY/3DPlanner/src/uav_frontier_exploration_3d_ros2/rviz/frontier_explorer_smoke.rviz
```

## E. Planner Only

Start planner and wait for real `/odom` and `/octomap_binary`:

```bash
cd /home/nuaa/ZHY/3DPlanner
source /opt/ros/humble/setup.bash
source install/setup.bash
export ROS_LOG_DIR=/home/nuaa/ZHY/3DPlanner/logs/ros
ros2 launch uav_frontier_exploration_3d_ros2 frontier_explorer.launch.py
```

Script:

```bash
/home/nuaa/ZHY/3DPlanner/src/uav_frontier_exploration_3d_ros2/scripts/run_planner_only.sh
```

## F. View Topics

```bash
source /opt/ros/humble/setup.bash
source /home/nuaa/ZHY/3DPlanner/install/setup.bash
ros2 topic list
ros2 topic echo /planner_status --once
ros2 topic echo /global_path --once
ros2 topic echo /smoothed_path --once
ros2 topic echo /way_point --once
```

Runtime topic check script:

```bash
/home/nuaa/ZHY/3DPlanner/src/uav_frontier_exploration_3d_ros2/scripts/check_runtime_topics.sh
```

## H. Gazebo Simulation

Headless Gazebo smoke test:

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

## I. Gazebo Follow-Path Demo

Headless follow-path test:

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

In follow-path mode `/odom` is published by `path_following_uav_simulator`, not by `fake_odom_publisher`.

The Gazebo `simple_uav` model is synchronized by the loaded `gazebo_model_pose_sync` WorldPlugin. The monitor requires `/gazebo_model_pose` and `/gazebo_model_path`; RViz marker motion alone is not enough to pass.

RViz follow-path config:

```bash
rviz2 -d /home/nuaa/ZHY/3DPlanner/install/uav_frontier_exploration_3d_ros2/share/uav_frontier_exploration_3d_ros2/rviz/frontier_explorer_simulation.rviz
```

## G. RViz Manual Displays

```text
Fixed Frame: map
TF
MarkerArray: /frontier_markers
MarkerArray: /planner_debug_markers
Path: /global_path
Path: /smoothed_path
Pose: /exploration_goal
Pose: /way_point
```

If RViz has GLX/OpenGL problems:

```bash
export QT_QPA_PLATFORM=xcb
export QT_XCB_GL_INTEGRATION=none
export LIBGL_ALWAYS_SOFTWARE=1
rviz2
```

If the workaround above still fails inside Codex or another restricted remote session, use a normal desktop/remote-display session with working OpenGL/GLX. The planner and follow-path headless tests do not depend on RViz.

## H. Gazebo Simulation Commands

Use these from a normal Ubuntu desktop terminal for GUI/RViz. Codex sandbox GUI checks may fail with GLX context errors even when the planner chain passes.

Gazebo headless validation:

```bash
/home/nuaa/ZHY/3DPlanner/src/uav_frontier_exploration_3d_ros2/scripts/run_gazebo_frontier_headless.sh
```

Expected output:

```text
GAZEBO_SMOKE_TEST_PASS
GOAL_PATH_FOUND frontiers=310 clusters=1 path_points=10 expanded_nodes=10
```

Gazebo GUI:

```bash
/home/nuaa/ZHY/3DPlanner/src/uav_frontier_exploration_3d_ros2/scripts/run_gazebo_frontier_gui.sh
```

This uses `world_variant:=with_uav spawn_uav:=false`, so the UAV is embedded in the world and does not depend on the dynamic `/spawn_entity` service.

Gazebo + RViz:

```bash
/home/nuaa/ZHY/3DPlanner/src/uav_frontier_exploration_3d_ros2/scripts/run_gazebo_frontier_with_rviz.sh
```

This also uses the world-embedded UAV fallback and plain `gzclient`, avoiding `libgazebo_ros_eol_gui.so`.

Dynamic spawn debug mode:

```bash
cd /home/nuaa/ZHY/3DPlanner
source /opt/ros/humble/setup.bash
source install/setup.bash
export ROS_LOG_DIR=/home/nuaa/ZHY/3DPlanner/logs/ros
ros2 launch uav_frontier_exploration_3d_ros2 gazebo_frontier_smoke.launch.py gui:=false rviz:=false world_variant:=plain spawn_uav:=true
```

Fallback headless with built-in UAV:

```bash
cd /home/nuaa/ZHY/3DPlanner
source /opt/ros/humble/setup.bash
source install/setup.bash
export ROS_LOG_DIR=/home/nuaa/ZHY/3DPlanner/logs/ros
ros2 launch uav_frontier_exploration_3d_ros2 gazebo_frontier_smoke.launch.py gui:=false rviz:=false world_variant:=with_uav spawn_uav:=false
```

Clean this Gazebo test:

```bash
/home/nuaa/ZHY/3DPlanner/src/uav_frontier_exploration_3d_ros2/scripts/cleanup_gazebo.sh
```

## I. RViz Full Markers And Local Gazebo World

RViz full config with marker displays:

```bash
rviz2 -d /home/nuaa/ZHY/3DPlanner/install/uav_frontier_exploration_3d_ros2/share/uav_frontier_exploration_3d_ros2/rviz/frontier_explorer_full.rviz
```

The full config includes:

```text
MarkerArray: /frontier_markers
MarkerArray: /planner_debug_markers
Path: /global_path
Path: /smoothed_path
Pose: /exploration_goal
Pose: /way_point
Odometry: /odom
Fixed Frame: map
```

Open only the local Gazebo world, with no remote model database dependency:

```bash
/home/nuaa/ZHY/3DPlanner/src/uav_frontier_exploration_3d_ros2/scripts/run_gazebo_world_only.sh
```

Run planner simulated inputs only, useful with RViz when Gazebo GUI is being debugged separately:

```bash
/home/nuaa/ZHY/3DPlanner/src/uav_frontier_exploration_3d_ros2/scripts/run_planner_sim_inputs_only.sh
```

Standalone Gazebo GUI using the local world and writable Gazebo home:

```bash
/home/nuaa/ZHY/3DPlanner/src/uav_frontier_exploration_3d_ros2/scripts/run_gazebo_frontier_gui_standalone.sh
```

Desktop RViz fake-topic smoke test:

```bash
/home/nuaa/ZHY/3DPlanner/src/uav_frontier_exploration_3d_ros2/scripts/run_smoke_test_with_rviz_desktop.sh
```

Minimal RViz config:

```bash
cd /home/nuaa/ZHY/3DPlanner
source /opt/ros/humble/setup.bash
source install/setup.bash
export ROS_LOG_DIR=/home/nuaa/ZHY/3DPlanner/logs/ros
rviz2 -d /home/nuaa/ZHY/3DPlanner/src/uav_frontier_exploration_3d_ros2/rviz/frontier_explorer_minimal.rviz
```

Record Gazebo simulation bag:

```bash
cd /home/nuaa/ZHY/3DPlanner
source /opt/ros/humble/setup.bash
source install/setup.bash
mkdir -p /home/nuaa/ZHY/3DPlanner/reports/bags
ros2 bag record -o /home/nuaa/ZHY/3DPlanner/reports/bags/uav_frontier_gazebo \
  /odom /octomap_binary /planner_status /exploration_goal \
  /global_path /smoothed_path /way_point \
  /frontier_markers /planner_debug_markers
```

## J. Multi-cycle Exploration Loop

Clean this project's Gazebo/ROS leftovers:

```bash
/home/nuaa/ZHY/3DPlanner/src/uav_frontier_exploration_3d_ros2/scripts/cleanup_gazebo.sh
```

Headless autonomous exploration loop:

```bash
/home/nuaa/ZHY/3DPlanner/src/uav_frontier_exploration_3d_ros2/scripts/run_exploration_loop_headless.sh
```

Gazebo + RViz exploration loop, run from a normal Ubuntu desktop terminal:

```bash
/home/nuaa/ZHY/3DPlanner/src/uav_frontier_exploration_3d_ros2/scripts/run_exploration_loop_with_rviz.sh
```

Export exploration loop CSV/plots:

```bash
cd /home/nuaa/ZHY/3DPlanner
source /opt/ros/humble/setup.bash
source install/setup.bash
/home/nuaa/ZHY/3DPlanner/src/uav_frontier_exploration_3d_ros2/scripts/export_exploration_loop_plot.py
```

Exploration outputs:

```text
reports/exploration_loop_coverage.csv
reports/exploration_loop_goals.csv
reports/exploration_loop_uav_trail.csv
reports/exploration_loop_global_paths.csv
reports/exploration_loop_plot_xy.png
reports/exploration_loop_plot_3d.png
reports/exploration_loop_summary.json
```

Current stable exploration-loop baseline:

```text
coverage_final >= 0.75
coverage growth >= 0.25
goal_count >= 4
trail_length >= 4.0 m
explicit PASS/FAIL monitor exit
```

## K. Large Exploration Scene

Headless large-scene validation:

```bash
cd /home/nuaa/ZHY/3DPlanner
source /opt/ros/humble/setup.bash
source install/setup.bash
export ROS_LOG_DIR=/home/nuaa/ZHY/3DPlanner/logs/ros
src/uav_frontier_exploration_3d_ros2/scripts/run_exploration_loop_large_headless.sh
```

Gazebo + RViz large-scene visualization, run from a normal Ubuntu desktop terminal:

```bash
cd /home/nuaa/ZHY/3DPlanner
source /opt/ros/humble/setup.bash
source install/setup.bash
export ROS_LOG_DIR=/home/nuaa/ZHY/3DPlanner/logs/ros
src/uav_frontier_exploration_3d_ros2/scripts/run_exploration_loop_large_with_rviz.sh
```

Export large-scene CSV/plots:

```bash
cd /home/nuaa/ZHY/3DPlanner
source /opt/ros/humble/setup.bash
source install/setup.bash
src/uav_frontier_exploration_3d_ros2/scripts/export_exploration_loop_large_plot.py
```

Large-scene outputs:

```text
reports/large_exploration_loop_coverage.csv
reports/large_exploration_loop_goals.csv
reports/large_exploration_loop_uav_trail.csv
reports/large_exploration_loop_global_paths.csv
reports/large_exploration_loop_plot_xy.png
reports/large_exploration_loop_plot_3d.png
reports/large_exploration_loop_summary.json
reports/large_exploration_scene_report.md
reports/large_exploration_loop_test_report.md
```

Validated large-scene baseline:

```text
coverage_target = 0.90
coverage_start = 0.052
coverage_final = 0.905
goal_count = 36
trail_length = 129.78 m
```
