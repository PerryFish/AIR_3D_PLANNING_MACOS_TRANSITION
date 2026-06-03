#!/usr/bin/env bash
set -e

source /opt/ros/humble/setup.bash
source /home/nuaa/ZHY/3DPlanner/install/setup.bash

echo "=== nodes ==="
ros2 node list || true

echo "=== topics ==="
ros2 topic list || true

echo "=== topic info ==="
ros2 topic info /odom || true
ros2 topic info /octomap_binary || true
ros2 topic info /planner_status || true
ros2 topic info /exploration_goal || true
ros2 topic info /global_path || true
ros2 topic info /smoothed_path || true
ros2 topic info /way_point || true
ros2 topic info /frontier_markers || true
ros2 topic info /planner_debug_markers || true
