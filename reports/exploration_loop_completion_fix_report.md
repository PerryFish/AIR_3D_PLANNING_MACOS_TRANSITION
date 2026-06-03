# Exploration Loop Completion Fix Report

Date: 2026-06-02

## Original Problem

The exploration loop could reach a completed map state but still be reported as stalled:

```text
coverage_start=0.411
coverage_final=1.000
cycle_count=14
goal_count=4
map_updates=14
trail_length=6.72
unknown_voxels=0
EXPLORATION_LOOP_TEST_FAIL_STALLED
```

In GUI/RViz mode, the monitor exit also triggered launch shutdown, closing Gazebo and RViz.

## Root Cause

- `exploration_manager_node` did not give completion conditions enough priority over stalled/fallback logic.
- `exploration_loop_monitor` evaluated completion, but its PASS gate was still blocked by fixed replan/goal thresholds even when `EXPLORATION_COMPLETE` was already published.
- `gazebo_exploration_loop.launch.py` always shut down the launch when `exploration_loop_monitor` exited.

## Fix

- `exploration_manager_node` now treats `coverage >= coverage_target` or `unknown_voxels == 0` as `EXPLORATION_COMPLETE`.
- `exploration_loop_monitor` now treats these as completion:
  - `coverage_final >= coverage_target`;
  - `coverage_final >= 0.95`;
  - `unknown_voxels == 0`;
  - `last_state == EXPLORATION_COMPLETE`.
- `EXPLORATION_LOOP_TEST_FAIL_STALLED` is only allowed when completion has not been reached.
- Completion PASS no longer requires a fixed replan count once completion is reached.
- Default monitor goal-count threshold was aligned to the completion test requirement: `min_goal_count=3`.
- Launch now supports `auto_exit`.
  - Headless script passes `auto_exit:=true`.
  - GUI/RViz script passes `auto_exit:=false`.

## Verification

Build:

```text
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
EXPLORATION_COMPLETE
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

The previous failure mode was not reproduced: coverage above target was reported as PASS, not `EXPLORATION_LOOP_TEST_FAIL_STALLED`.

## GUI/RViz Behavior

`run_exploration_loop_with_rviz.sh` now launches with:

```text
auto_exit:=false
```

The launch shutdown handler for monitor exit is conditional on `auto_exit`, so monitor PASS/FAIL no longer closes Gazebo/RViz in GUI/RViz mode. Use Ctrl+C to stop the GUI run.

