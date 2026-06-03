#!/usr/bin/env bash
set -e

cd /home/nuaa/ZHY/3DPlanner
source /opt/ros/humble/setup.bash
source install/setup.bash
export ROS_LOG_DIR=/home/nuaa/ZHY/3DPlanner/logs/ros
export HOME=/home/nuaa/ZHY/3DPlanner
export GAZEBO_MASTER_URI=http://127.0.0.1:11355
mkdir -p /home/nuaa/ZHY/3DPlanner/logs/gazebo
mkdir -p /home/nuaa/ZHY/3DPlanner/.gazebo

ros2 launch uav_frontier_exploration_3d_ros2 gazebo_frontier_smoke.launch.py \
  gui:=true \
  rviz:=false \
  world_variant:=local_with_uav \
  spawn_uav:=false \
  follow_path:=true \
  publish_fake_odom:=false \
  monitor:=true
