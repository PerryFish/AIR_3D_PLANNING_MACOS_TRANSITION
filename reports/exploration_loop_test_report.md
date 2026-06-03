# Exploration Loop Test Report

Date: 2026-06-02

## Build

Command:

```bash
cd /home/nuaa/ZHY/3DPlanner
source /opt/ros/humble/setup.bash
colcon build --symlink-install --event-handlers console_direct+
```

Result: passed.

## Regression Tests

Original smoke:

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
GAZEBO_MODEL_MOVED
simulated_moved=2.00
gazebo_model_distance=2.00
```

All three regression scripts returned exit code `0`.

## Exploration Loop Headless

Command:

```bash
/home/nuaa/ZHY/3DPlanner/src/uav_frontier_exploration_3d_ros2/scripts/run_exploration_loop_headless.sh
```

Result:

```text
EXPLORATION_LOOP_TEST_PASS
coverage_start=0.411
coverage_final=0.853
cycle_count=11
goal_count=6
replan_count=8
trail_length=5.55
final_state=GOAL_REACHED
```

This satisfies the stage minimum:

```text
cycle_count >= 3
goal_count >= 3
coverage_final > coverage_start + 0.20
coverage_final >= 0.60
trail_length >= 5.0 m
```

## Export Validation

Command:

```bash
/home/nuaa/ZHY/3DPlanner/src/uav_frontier_exploration_3d_ros2/scripts/export_exploration_loop_plot.py
```

Result:

```text
EXPORT_EXPLORATION_LOOP_PLOT_PASS
coverage_start=0.411
coverage_final=0.790
cycle_count=10
goal_count=7
trail_points=168
trail_length=5.01
```

Generated files:

```text
reports/exploration_loop_coverage.csv
reports/exploration_loop_goals.csv
reports/exploration_loop_uav_trail.csv
reports/exploration_loop_global_paths.csv
reports/exploration_loop_plot_xy.png
reports/exploration_loop_plot_3d.png
reports/exploration_loop_summary.json
```

## Current Status

The system has been upgraded from a single point-to-point path-follow demo to a headless-verifiable unknown-scene exploration planning demo with dynamic OctoMap updates, multiple goals, repeated replans, moving UAV odometry/model, and coverage metrics.
