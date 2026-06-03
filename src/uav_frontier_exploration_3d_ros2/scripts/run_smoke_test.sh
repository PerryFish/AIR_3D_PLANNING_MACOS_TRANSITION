#!/usr/bin/env bash
set -e

cd /home/nuaa/ZHY/3DPlanner
source /opt/ros/humble/setup.bash
source install/setup.bash
export ROS_LOG_DIR=/home/nuaa/ZHY/3DPlanner/logs/ros

timeout 12 ros2 launch uav_frontier_exploration_3d_ros2 smoke_test_frontier_explorer.launch.py
