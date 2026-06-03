# Large Exploration Loop Test Report

## Validation Summary

Large scene headless validation passed.

```text
EXPLORATION_LOOP_TEST_PASS
coverage_start=0.052
coverage_final=0.905
goal_count=36
replan_count=17
map_updates=235
trail_length=130.65 m at PASS
unknown_voxels=3406
```

The export run also passed:

```text
EXPORT_EXPLORATION_LOOP_LARGE_PLOT_PASS
```

Export summary:

```text
coverage_start=0.052
coverage_final=0.905
cycle_count=235
goal_count=36
trail_length=129.78 m
```

## Regression Results

The existing stable tests were rerun after the large-scene changes:

```text
SMOKE_TEST_PASS
GAZEBO_SMOKE_TEST_PASS
GAZEBO_FOLLOW_PATH_TEST_PASS
EXPLORATION_LOOP_TEST_PASS
```

Small scene remains the quick test. Large scene is the visual and longer-distance exploration validation.

## Outputs

```text
reports/large_exploration_loop_coverage.csv
reports/large_exploration_loop_goals.csv
reports/large_exploration_loop_uav_trail.csv
reports/large_exploration_loop_global_paths.csv
reports/large_exploration_loop_plot_xy.png
reports/large_exploration_loop_plot_3d.png
reports/large_exploration_loop_summary.json
```

## Notes

- `coverage_target:=0.90` is used for the large scene.
- The large mapper reported 35845 ground-truth cells at startup.
- The UAV traveled over 100 m during the large validation, so this is no longer a short point-to-point demo.
- Gazebo model-level motion remains active through `gazebo_model_pose_sync_plugin`.

## Next Step

To move toward real deployment, replace simulated `/odom` and simulated `/octomap_binary` with real localization and mapping outputs, while keeping the planner, manager, RViz configs, and validation monitors available for comparison.

