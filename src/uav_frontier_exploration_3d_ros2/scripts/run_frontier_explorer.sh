#!/usr/bin/env bash
set -e

WORKSPACE=${WORKSPACE:-/home/nuaa/ZHY/3DPlanner}

source /opt/ros/humble/setup.bash

cd "$WORKSPACE"

if [ -f install/setup.bash ]; then
  source install/setup.bash
fi

export ROS_LOG_DIR=/home/nuaa/ZHY/3DPlanner/logs/ros

ros2 launch uav_frontier_exploration_3d_ros2 frontier_explorer.launch.py
