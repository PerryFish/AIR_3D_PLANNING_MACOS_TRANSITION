#!/usr/bin/env bash
set -e

cd /home/nuaa/ZHY/3DPlanner
source /opt/ros/humble/setup.bash
source install/setup.bash
export ROS_LOG_DIR=/home/nuaa/ZHY/3DPlanner/logs/ros
export HOME=/home/nuaa/ZHY/3DPlanner

/home/nuaa/ZHY/3DPlanner/src/uav_frontier_exploration_3d_ros2/scripts/cleanup_gazebo.sh || true
trap '/home/nuaa/ZHY/3DPlanner/src/uav_frontier_exploration_3d_ros2/scripts/cleanup_gazebo.sh || true' EXIT

if [ -z "${GAZEBO_MASTER_URI:-}" ]; then
  for port in 11355 11357 11358 11359 11360 11361 11362 11363; do
    if ! ss -ltn | awk '{print $4}' | grep -q ":${port}$"; then
      export GAZEBO_MASTER_URI="http://127.0.0.1:${port}"
      break
    fi
  done
fi
echo "GAZEBO_MASTER_URI=${GAZEBO_MASTER_URI}"
export LIBGL_ALWAYS_SOFTWARE=1
unset DISPLAY
mkdir -p /home/nuaa/ZHY/3DPlanner/logs/gazebo
mkdir -p /home/nuaa/ZHY/3DPlanner/.gazebo

timeout 320 ros2 launch uav_frontier_exploration_3d_ros2 gazebo_exploration_loop.launch.py \
  gui:=false \
  rviz:=false \
  world_variant:=large \
  map_variant:=large \
  coverage_target:=0.90 \
  max_cycles:=40 \
  max_runtime_sec:=300.0 \
  sensor_range:=4.0 \
  prefer_active_path:=true \
  planner_min_x:=-1.5 \
  planner_max_x:=31.5 \
  planner_min_y:=-10.5 \
  planner_max_y:=10.5 \
  planner_planning_rate_hz:=0.05 \
  planner_max_goal_distance:=45.0 \
  planner_max_planning_time:=4.0 \
  planner_max_expanded_nodes:=220000 \
  mapper_min_x:=-1.0 \
  mapper_max_x:=31.0 \
  mapper_min_y:=-10.0 \
  mapper_max_y:=10.0 \
  monitor_min_goal_count:=8 \
  monitor_min_replan_count:=3 \
  monitor_min_trail_length:=15.0 \
  monitor_min_map_updates:=15 \
  monitor_min_coverage_growth:=0.45 \
  monitor_stall_timeout_sec:=45.0 \
  monitor_completion_satisfies_planning:=false \
  auto_exit:=true
