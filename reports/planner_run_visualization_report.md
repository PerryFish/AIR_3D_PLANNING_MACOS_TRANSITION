# Planner Run And Visualization Report

## 1. Goal

This stage keeps the already passing algorithm path stable and hardens runtime usage:

- Reconfirm headless smoke test.
- Add one-command run scripts.
- Add RViz smoke launch and RViz config.
- Document final commands.
- Record visualization issues if the display environment blocks RViz.

## 2. Current Smoke Test Result

Command executed:

```bash
cd /home/nuaa/ZHY/3DPlanner
source /opt/ros/humble/setup.bash
source install/setup.bash
export ROS_LOG_DIR=/home/nuaa/ZHY/3DPlanner/logs/ros
timeout 12 ros2 launch uav_frontier_exploration_3d_ros2 smoke_test_frontier_explorer.launch.py
```

Observed output:

```text
SMOKE_TEST_PASS
GOAL_PATH_FOUND frontiers=239 clusters=1 path_points=8 expanded_nodes=8
global_path=1(8)
smoothed_path=1(4)
waypoint=1
frontier_markers=1
debug_markers=1
```

The command exits with code 124 because the outer `timeout 12` stops the still-running launch after the monitor has already printed `SMOKE_TEST_PASS`.

## 3. Added Or Modified Files

- `scripts/run_smoke_test.sh`
- `scripts/run_planner_only.sh`
- `scripts/run_smoke_test_with_rviz.sh`
- `scripts/check_runtime_topics.sh`
- `scripts/check_topics.sh`
- `scripts/run_frontier_explorer.sh`
- `launch/smoke_test_with_rviz.launch.py`
- `rviz/frontier_explorer_smoke.rviz`
- `README.md`
- `reports/final_run_commands.md`
- `reports/planner_run_visualization_report.md`

Core planner algorithms and existing fake nodes were not removed.

## 4. Added Scripts

- `run_smoke_test.sh`: headless smoke test.
- `run_planner_only.sh`: planner only, waits for real `/odom` and `/octomap_binary`.
- `run_smoke_test_with_rviz.sh`: fake odom + fake octomap + planner + RViz.
- `check_runtime_topics.sh`: prints nodes, topics, and key topic info.

## 5. Added Launch

`launch/smoke_test_with_rviz.launch.py` starts:

- `fake_odom_publisher`
- `fake_octomap_publisher`
- `frontier_explorer_node`
- `rviz2`

It loads:

- `config/frontier_explorer.yaml`
- `rviz/frontier_explorer_smoke.rviz`

## 6. RViz Configuration

Created `rviz/frontier_explorer_smoke.rviz`.

Configured fixed frame:

```text
map
```

Configured displays:

- TF
- MarkerArray `/frontier_markers`
- MarkerArray `/planner_debug_markers`
- Path `/global_path`
- Path `/smoothed_path`
- Pose `/exploration_goal`
- Pose `/way_point`

## 7. Headless Smoke Test Status

Headless smoke test still passes with:

```text
SMOKE_TEST_PASS
GOAL_PATH_FOUND
```

## 8. RViz Launch Status

RViz launch should be run with:

```bash
cd /home/nuaa/ZHY/3DPlanner
source /opt/ros/humble/setup.bash
source install/setup.bash
export ROS_LOG_DIR=/home/nuaa/ZHY/3DPlanner/logs/ros
ros2 launch uav_frontier_exploration_3d_ros2 smoke_test_with_rviz.launch.py
```

Actual launch check on 2026-06-02:

```text
[INFO] [rviz2-4]: process started
[rviz2-4] Unable to create glx context
[rviz2-4] Failed to create an OpenGL context. BadValue (integer parameter out of range for operation)
[rviz2-4] RenderingAPIException: Unable to create a suitable GLXContext
```

Display diagnostics:

```text
DISPLAY=:0
glxinfo: X_GLXCreateNewContext BadValue
rviz2 --help: available
```

The RViz launch file starts correctly, and fake odom/map plus planner start correctly. RViz cannot render in the current graphical environment because GLX/OpenGL context creation fails.

Attempted workaround:

```bash
export QT_QPA_PLATFORM=xcb
export QT_XCB_GL_INTEGRATION=none
export LIBGL_ALWAYS_SOFTWARE=1
timeout 10 ros2 launch uav_frontier_exploration_3d_ros2 smoke_test_with_rviz.launch.py
```

Result: same GLX context error in this environment.

If RViz cannot open in the active graphical session, check:

```bash
echo $DISPLAY
glxinfo | head || true
rviz2 --help | head || true
```

Try:

```bash
export QT_QPA_PLATFORM=xcb
export QT_XCB_GL_INTEGRATION=none
export LIBGL_ALWAYS_SOFTWARE=1
rviz2
```

If this still fails, run RViz from a local desktop session with working OpenGL/GLX, update GPU/Mesa drivers, or use a VNC/remote desktop configuration that supports OpenGL.

## 9. Recommended Commands

Headless baseline:

```bash
/home/nuaa/ZHY/3DPlanner/src/uav_frontier_exploration_3d_ros2/scripts/run_smoke_test.sh
```

View planning result in RViz:

```bash
/home/nuaa/ZHY/3DPlanner/src/uav_frontier_exploration_3d_ros2/scripts/run_smoke_test_with_rviz.sh
```

Check runtime topics:

```bash
/home/nuaa/ZHY/3DPlanner/src/uav_frontier_exploration_3d_ros2/scripts/check_runtime_topics.sh
```

## 10. Next Stage Inputs

To connect real localization and mapping, provide:

- `/odom`: `nav_msgs/msg/Odometry`
- `/octomap_binary`: `octomap_msgs/msg/Octomap`

Expected planner outputs:

- `/exploration_goal`
- `/global_path`
- `/smoothed_path`
- `/way_point`
- `/frontier_markers`
- `/planner_debug_markers`
- `/planner_status`
