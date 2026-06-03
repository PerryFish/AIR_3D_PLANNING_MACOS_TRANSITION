# Multi-cycle Exploration Loop Development Report

Date: 2026-06-02

## Goal

The previous Gazebo/RViz demo verified one planner output path and path following. This stage adds a headless-verifiable multi-cycle exploration simulation:

```text
UAV odom -> dynamic observed OctoMap -> frontier planner -> path follower -> updated odom -> next map update
```

## Added Components

- `simulated_exploration_mapper`: keeps a ground-truth occupancy grid and an observed grid, reveals cells around `/odom`, publishes dynamic `/octomap_binary`, `/observed_map_markers`, `/exploration_coverage_markers`, and JSON `/exploration_metrics`.
- `exploration_manager_node`: watches planner/path/coverage state and publishes `/exploration_state` plus `/exploration_summary`. It can publish fallback coverage sweep paths when the simplified frontier planner is stuck at an already reached frontier or reports no valid frontier.
- `exploration_loop_monitor`: validates the loop in headless mode using coverage growth, map updates, multiple goals, replans, and UAV trail length.
- `gazebo_exploration_loop.launch.py`: starts Gazebo headless/GUI, dynamic mapper, planner, path follower, manager, monitor, and optional RViz.
- `frontier_explorer_exploration_loop.rviz`: displays odom, UAV marker/trail, planner paths/goals, frontier/debug markers, observed map, and coverage markers.

## Dynamic Map Model

The mapper uses a local ground-truth map matching `frontier_test_with_uav_local.world` at a coarse voxel resolution. Unknown cells are revealed within `sensor_range` around the simulated UAV. Occupied/free state is copied from ground truth into the observed map, then published as `/octomap_binary`.

Initial coverage is intentionally partial. In the verified run, coverage started at `0.411` and grew as the UAV moved.

## Exploration Manager Behavior

The core planner remains unchanged. In this simplified dynamic-map setup, the planner can repeatedly publish a single-point path near an already reached frontier. The manager detects that condition and publishes a coverage sweep fallback path so the exploration loop continues to reveal the map. This is a first-stage simulation manager behavior, not a replacement for the planner.

Completion is not based on one path. The headless monitor requires:

- coverage target reached;
- coverage growth at least `0.20`;
- at least 3 distinct goals;
- at least 3 replans;
- UAV trail length at least `5.0 m`;
- dynamic map updates.

## Outputs

```text
reports/exploration_loop_coverage.csv
reports/exploration_loop_goals.csv
reports/exploration_loop_uav_trail.csv
reports/exploration_loop_global_paths.csv
reports/exploration_loop_plot_xy.png
reports/exploration_loop_plot_3d.png
reports/exploration_loop_summary.json
```

## Next Work

To raise the coverage target toward `0.93`, replace the spherical reveal model with ray casting, add stronger reached-frontier blacklisting in frontier selection, and then replace simulated `/odom` and `/octomap_binary` with real localization and mapping topics.
