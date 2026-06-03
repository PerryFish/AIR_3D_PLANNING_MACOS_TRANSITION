#!/usr/bin/env python3
import os
import runpy

os.environ["EXPLORATION_EXPORT_PREFIX"] = "large_exploration_loop"
os.environ["EXPLORATION_EXPORT_COVERAGE_TARGET"] = "0.90"
os.environ["EXPLORATION_EXPORT_MIN_COVERAGE_GROWTH"] = "0.55"
os.environ["EXPLORATION_EXPORT_MIN_GOALS"] = "8"
os.environ["EXPLORATION_EXPORT_MIN_TRAIL_LENGTH"] = "15.0"
os.environ["EXPLORATION_EXPORT_TIMEOUT_SEC"] = "420.0"
os.environ["EXPLORATION_EXPORT_LAUNCH_ARGS"] = (
    "gui:=false rviz:=false world_variant:=large map_variant:=large "
    "coverage_target:=0.90 max_cycles:=40 max_runtime_sec:=300.0 sensor_range:=4.0 "
    "prefer_active_path:=true "
    "planner_min_x:=-1.5 planner_max_x:=31.5 planner_min_y:=-10.5 planner_max_y:=10.5 "
    "planner_planning_rate_hz:=0.05 "
    "planner_max_goal_distance:=45.0 planner_max_planning_time:=4.0 planner_max_expanded_nodes:=220000 "
    "mapper_min_x:=-1.0 mapper_max_x:=31.0 mapper_min_y:=-10.0 mapper_max_y:=10.0 "
    "monitor_min_goal_count:=8 monitor_min_replan_count:=3 monitor_min_trail_length:=15.0 "
    "monitor_min_map_updates:=15 monitor_min_coverage_growth:=0.45 "
    "monitor_stall_timeout_sec:=45.0 "
    "monitor_completion_satisfies_planning:=false auto_exit:=true"
)

runpy.run_path(
    "/home/nuaa/ZHY/3DPlanner/src/uav_frontier_exploration_3d_ros2/scripts/export_exploration_loop_plot.py",
    run_name="__main__",
)
