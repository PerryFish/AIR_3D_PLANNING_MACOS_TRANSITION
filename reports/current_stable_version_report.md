# Current Stable Version Report

Generated: 2026-06-02 17:23 CST

## 1. Current Version Status

The current `/home/nuaa/ZHY/3DPlanner/src/uav_frontier_exploration_3d_ros2` version is stable after audit. The original planner smoke test, Gazebo headless smoke test, Gazebo model-level follow-path test, and follow-path plot export were all verified from fresh command output.

No rollback is recommended.

## 2. Backup Status

Tar backup created:

```text
/home/nuaa/ZHY/3DPlanner/backups/uav_frontier_exploration_3d_ros2_after_follow_path_20260602_170944.tar.gz
```

Backup size observed:

```text
714K
```

Git repository status:

```text
git top-level: /home/nuaa
```

The ROS2 package is not an isolated git repository. Creating `backup/follow-path-demo-*` failed because of an existing ref path conflict. Creating `backup-follow-path-demo-*` also failed because `/home/nuaa/.git/refs` is read-only in this environment. The tar backup is the reliable rollback artifact for this audit.

## 3. Misoperation Review

Core planner and smoke files still exist:

```text
src/frontier_explorer_node.cpp
src/frontier_detector.cpp
src/frontier_clusterer.cpp
src/frontier_selector.cpp
src/global_planner_3d.cpp
src/path_smoother.cpp
src/replan_manager.cpp
src/fake_odom_publisher.cpp
src/fake_octomap_publisher.cpp
src/simulated_octomap_publisher.cpp
launch/smoke_test_frontier_explorer.launch.py
launch/gazebo_frontier_smoke.launch.py
```

Command output:

```text
Core files check passed.
```

No core planner file deletion was found.

## 4. Modified / Added File Areas

Key current files include:

```text
src/path_following_uav_simulator.cpp
src/gazebo_follow_path_monitor.cpp
src/gazebo_model_pose_sync.cpp
src/gazebo_model_pose_sync_plugin.cpp
launch/gazebo_frontier_smoke.launch.py
rviz/frontier_explorer_simulation.rviz
worlds/frontier_test_with_uav_local.world
scripts/run_gazebo_frontier_headless.sh
scripts/run_gazebo_follow_path_headless.sh
scripts/run_gazebo_follow_path_gui.sh
scripts/run_gazebo_follow_path_with_rviz.sh
scripts/export_gazebo_follow_path_plot.py
reports/gazebo_follow_path_demo_report.md
reports/final_run_commands.md
```

Audit-time safety hardening:

```text
launch/gazebo_frontier_smoke.launch.py now honors external GAZEBO_MASTER_URI.
run_gazebo_frontier_headless.sh chooses a free Gazebo master port if GAZEBO_MASTER_URI is unset.
run_gazebo_follow_path_headless.sh chooses a free Gazebo master port if GAZEBO_MASTER_URI is unset.
export_gazebo_follow_path_plot.py chooses a free Gazebo master port and sets ROS_LOG_DIR before rclpy.init().
```

Reason: ports `11348`, `11349`, and `11355` were observed as LISTEN in the current environment without a visible `gzserver`/`gzclient` process, causing fixed-port `gzserver` startup to fail with `Address already in use`.

## 5. Build Result

Command:

```bash
cd /home/nuaa/ZHY/3DPlanner
source /opt/ros/humble/setup.bash
colcon build --symlink-install --event-handlers console_direct+
```

Fresh output:

```text
Finished <<< uav_frontier_exploration_3d_ros2
Summary: 1 package finished
```

## 6. Original Smoke Test Result

Command:

```bash
/home/nuaa/ZHY/3DPlanner/src/uav_frontier_exploration_3d_ros2/scripts/run_smoke_test.sh
```

Fresh output:

```text
GOAL_PATH_FOUND frontiers=239 clusters=1 path_points=8 expanded_nodes=8
SMOKE_TEST_PASS
```

The script exits with code `124` because it intentionally wraps the launch in `timeout 12`; the monitor passed before timeout.

## 7. Gazebo Headless Smoke Result

Command:

```bash
/home/nuaa/ZHY/3DPlanner/src/uav_frontier_exploration_3d_ros2/scripts/run_gazebo_frontier_headless.sh
```

Fresh output:

```text
GAZEBO_MASTER_URI=http://127.0.0.1:11357
Connected to gazebo master @ http://127.0.0.1:11357
GAZEBO_MODEL_SYNC_READY model_name=simple_uav method=ModelPlugin::SetWorldPose
GOAL_PATH_FOUND frontiers=310 clusters=1 path_points=10 expanded_nodes=10
GAZEBO_SMOKE_TEST_PASS
```

Headless Gazebo logs `Can't open display` and `Rendering will be disabled`; this is expected in headless mode and does not affect the planner or model sync validation.

## 8. Follow-Path Headless Result

Command:

```bash
/home/nuaa/ZHY/3DPlanner/src/uav_frontier_exploration_3d_ros2/scripts/run_gazebo_follow_path_headless.sh
```

Fresh output:

```text
GAZEBO_MASTER_URI=http://127.0.0.1:11357
GAZEBO_MODEL_SYNC_READY model_name=simple_uav method=ModelPlugin::SetWorldPose
GOAL_PATH_FOUND frontiers=310 clusters=1 path_points=10 expanded_nodes=10
FOLLOW_CHECK ... trail_points=100 ... simulated_moved=2.48 ... gazebo_model_distance=2.48 odom_model_error=0.000 sim_pose_model_error=0.000 ...
GAZEBO_FOLLOW_PATH_TEST_PASS
GAZEBO_MODEL_MOVED model_name=simple_uav x=3.13 y=-0.24 z=1.24 distance=3.15
```

## 9. Gazebo Model Movement

The Gazebo `simple_uav` model is moved by:

```text
gazebo_model_pose_sync_plugin
```

Confirmed behavior:

```text
/simulated_uav_pose -> Gazebo WorldPlugin -> simple_uav SetWorldPose -> /gazebo_model_pose + /gazebo_model_path
```

The monitor requires Gazebo model feedback. RViz marker-only movement is not enough to pass.

## 10. RViz Marker / Trail Availability

RViz simulation config:

```text
rviz/frontier_explorer_simulation.rviz
```

Includes:

```text
/odom
/simulated_uav_marker
/uav_trail
/gazebo_model_pose
/gazebo_model_path
/global_path
/smoothed_path
/way_point
/exploration_goal
/frontier_markers
/planner_debug_markers
Fixed Frame: map
```

## 11. Export Outputs

Command:

```bash
/home/nuaa/ZHY/3DPlanner/src/uav_frontier_exploration_3d_ros2/scripts/export_gazebo_follow_path_plot.py
```

Fresh output:

```text
EXPORT_GAZEBO_FOLLOW_PATH_PLOT_PASS
```

Files confirmed:

```text
reports/gazebo_global_path.csv
reports/gazebo_smoothed_path.csv
reports/gazebo_uav_trail.csv
reports/gazebo_model_path.csv
reports/gazebo_follow_path_summary.json
reports/gazebo_follow_path_plot.png
reports/gazebo_model_path_plot.png
```

## 12. Final Recommended Commands

Build:

```bash
cd /home/nuaa/ZHY/3DPlanner
source /opt/ros/humble/setup.bash
colcon build --symlink-install --event-handlers console_direct+
source install/setup.bash
```

Original smoke:

```bash
/home/nuaa/ZHY/3DPlanner/src/uav_frontier_exploration_3d_ros2/scripts/run_smoke_test.sh
```

Gazebo headless smoke:

```bash
/home/nuaa/ZHY/3DPlanner/src/uav_frontier_exploration_3d_ros2/scripts/run_gazebo_frontier_headless.sh
```

Gazebo model-level follow-path headless:

```bash
/home/nuaa/ZHY/3DPlanner/src/uav_frontier_exploration_3d_ros2/scripts/run_gazebo_follow_path_headless.sh
```

Gazebo model-level follow-path with RViz, from a normal Ubuntu desktop terminal:

```bash
/home/nuaa/ZHY/3DPlanner/src/uav_frontier_exploration_3d_ros2/scripts/run_gazebo_follow_path_with_rviz.sh
```

Export plot:

```bash
/home/nuaa/ZHY/3DPlanner/src/uav_frontier_exploration_3d_ros2/scripts/export_gazebo_follow_path_plot.py
```

## 13. Keep / Rollback Decision

All no-rollback conditions are satisfied:

```text
colcon build passed
run_smoke_test.sh passed
run_gazebo_frontier_headless.sh passed
run_gazebo_follow_path_headless.sh passed
core planner files still exist
Gazebo/RViz scripts still exist
reports and path plot outputs exist
```

The fixed-port Gazebo issue was corrected with small safety hardening. It is not a reason to roll back the model-level follow-path work.

Decision: KEEP_CURRENT_VERSION
