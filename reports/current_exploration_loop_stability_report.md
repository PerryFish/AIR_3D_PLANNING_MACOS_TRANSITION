# Current Exploration Loop Stability Report

Date: 2026-06-02

## Current Stable Status

The current version is recommended as the stable exploration-loop baseline.

The main stability issues were fixed:

- cleanup now removes this project's Gazebo, launch, script, and node leftovers;
- single-point planner paths are rejected before being published as executable paths;
- the path follower reports `PATH_REJECTED_TOO_SHORT`;
- the manager detects short-path/stall conditions and triggers fallback motion;
- the monitor has clear PASS/FAIL exits.

## Latest Headless Test

```text
EXPLORATION_LOOP_TEST_PASS
coverage_start=0.411
coverage_final=0.793
cycle_count=9
goal_count=4
replan_count=2
map_updates=9
trail_length=4.35
unknown_voxels=376
short_path_reject_count=0
fallback_count=2
final_state=EXPLORATION_COMPLETE
```

The loop no longer remained stuck at `coverage=0.726`, and it did not enter an infinite `path_points=1` replan loop.

Completion is now prioritized over stall detection. `coverage >= coverage_target` or `unknown_voxels == 0` is reported as `EXPLORATION_COMPLETE` and can produce `EXPLORATION_LOOP_TEST_PASS`; it is not reported as `EXPLORATION_LOOP_TEST_FAIL_STALLED`.

## Completion Monitor Fix

The GUI/RViz run previously could close automatically because monitor exit caused launch shutdown. The exploration loop launch now has an `auto_exit` argument:

```text
headless: auto_exit:=true
GUI/RViz: auto_exit:=false
```

With `auto_exit:=false`, monitor PASS/FAIL does not close Gazebo or RViz; the user stops the session with Ctrl+C.

## Latest Export

```text
EXPORT_EXPLORATION_LOOP_PLOT_PASS
coverage_start=0.411
coverage_final=0.782
cycle_count=8
goal_count=4
trail_length=4.02
```

Files:

```text
reports/exploration_loop_coverage.csv
reports/exploration_loop_goals.csv
reports/exploration_loop_uav_trail.csv
reports/exploration_loop_global_paths.csv
reports/exploration_loop_plot_xy.png
reports/exploration_loop_plot_3d.png
reports/exploration_loop_summary.json
```

## Regression Status

```text
run_smoke_test.sh: passed
run_gazebo_frontier_headless.sh: passed
run_gazebo_follow_path_headless.sh: passed
```

## Recommended Commands

```bash
cd /home/nuaa/ZHY/3DPlanner
source /opt/ros/humble/setup.bash
source install/setup.bash
export ROS_LOG_DIR=/home/nuaa/ZHY/3DPlanner/logs/ros

src/uav_frontier_exploration_3d_ros2/scripts/cleanup_gazebo.sh
src/uav_frontier_exploration_3d_ros2/scripts/run_exploration_loop_headless.sh
src/uav_frontier_exploration_3d_ros2/scripts/export_exploration_loop_plot.py
```

Decision: KEEP_AS_STABLE_EXPLORATION_LOOP_BASELINE
