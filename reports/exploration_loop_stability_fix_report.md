# Exploration Loop Stability Fix Report

Date: 2026-06-02

## Original Problems

1. `cleanup_gazebo.sh` only killed a narrow set of Gazebo processes. Old project processes could remain after cleanup:
   - `gzserver --verbose ... frontier_test_with_uav_local.world`
   - `ros2 launch ... gazebo_frontier_smoke.launch.py`
   - `path_following_uav_simulator`
   - `simulated_octomap_publisher`
   - `frontier_explorer_node`

2. The exploration loop could enter a single-point path loop:

```text
GOAL_PATH_FOUND ... path_points=1
Ignoring single-point smoothed path in exploration-loop mode
coverage=0.726
trail_length=2.61
```

3. When UAV motion stopped, `replan_count` could keep increasing while coverage stayed flat.

## Root Cause

- `frontier_explorer_node` treated a path with `path_points=1` as a valid `GOAL_PATH_FOUND`. That path is not executable by the follower because it represents a goal at or too near the current UAV pose.
- `path_following_uav_simulator` previously only ignored one-point paths in exploration-loop mode. It did not publish a rejection state that the manager could act on.
- `exploration_manager_node` did not have explicit short-path, coverage-stall, or motion-stall detection.
- `cleanup_gazebo.sh` did not include ROS launch processes, shell wrappers, exploration nodes, or descendants of project launch processes.

## Fixes

- Rewrote `cleanup_gazebo.sh` to:
  - print project processes before cleanup;
  - match project command lines and child processes;
  - send SIGTERM first;
  - wait 2 seconds;
  - send SIGKILL only to remaining project processes;
  - avoid killing `ros2 daemon`;
  - avoid unrelated Gazebo workspaces unless the command line is tied to this project.

- Updated headless scripts:
  - cleanup before launch;
  - cleanup on exit;
  - automatically choose a free Gazebo master port;
  - bound runtime with `timeout`.

- Updated `frontier_explorer_node`:
  - added `min_executable_path_length`;
  - rejects `path_points < 2`, `smoothed_points < 2`, or too-short paths;
  - publishes `PATH_TOO_SHORT` instead of `GOAL_PATH_FOUND`;
  - does not publish invalid `/smoothed_path` to the follower.

- Updated `path_following_uav_simulator`:
  - publishes `PATH_REJECTED_TOO_SHORT` when a single-point path is received in exploration-loop mode.

- Updated `exploration_manager_node`:
  - counts short-path rejections;
  - detects coverage stall;
  - detects motion stall;
  - triggers coverage sweep fallback when planner output is not executable;
  - skips fallback goals closer than `fallback_goal_min_distance`;
  - publishes short-path/fallback/trail metrics in `/exploration_summary`.

- Updated `exploration_loop_monitor`:
  - pass threshold now requires `coverage_final >= 0.75`, growth `>= 0.25`, `goal_count >= 4`, `trail_length >= 4.0`, `map_updates >= 5`;
  - emits explicit failure labels for stalled, short-path-loop, no-motion, and no-coverage-growth cases;
  - exits instead of running indefinitely.

## Verification

Build:

```text
colcon build --symlink-install --event-handlers console_direct+
Summary: 1 package finished
```

Regression tests:

```text
SMOKE_TEST_PASS
GAZEBO_SMOKE_TEST_PASS
GAZEBO_FOLLOW_PATH_TEST_PASS
```

Exploration loop headless:

```text
EXPLORATION_LOOP_TEST_PASS
coverage_start=0.411
coverage_final=0.799
cycle_count=12
goal_count=6
replan_count=3
map_updates=12
trail_length=6.06
short_path_reject_count=0
fallback_count=3
final_state=FOLLOWING_PATH
```

Export:

```text
EXPORT_EXPLORATION_LOOP_PLOT_PASS
coverage_start=0.411
coverage_final=0.782
cycle_count=8
goal_count=4
trail_length=4.02
short_path_reject_count=0
```

Cleanup verification:

```text
Project Gazebo/ROS cleanup complete.
```

No matching project Gazebo/ROS processes remained in the final `ps` check.

## Decision

Decision: KEEP_AS_STABLE_EXPLORATION_LOOP_BASELINE
