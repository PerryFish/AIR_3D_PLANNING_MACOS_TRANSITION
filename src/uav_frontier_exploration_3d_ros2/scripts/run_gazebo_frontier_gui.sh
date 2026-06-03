#!/usr/bin/env bash
set -e

cd /home/nuaa/ZHY/3DPlanner
source /opt/ros/humble/setup.bash
source install/setup.bash
export ROS_LOG_DIR=/home/nuaa/ZHY/3DPlanner/logs/ros
mkdir -p /home/nuaa/ZHY/3DPlanner/logs/gazebo
mkdir -p /home/nuaa/ZHY/3DPlanner/.gazebo

ros2 launch uav_frontier_exploration_3d_ros2 gazebo_frontier_smoke.launch.py gui:=true rviz:=false world_variant:=local_with_uav spawn_uav:=false
