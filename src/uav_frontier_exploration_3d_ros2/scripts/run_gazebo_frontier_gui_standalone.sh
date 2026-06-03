#!/usr/bin/env bash
set -e

cd /home/nuaa/ZHY/3DPlanner
source /opt/ros/humble/setup.bash
source install/setup.bash
export ROS_LOG_DIR=/home/nuaa/ZHY/3DPlanner/logs/ros
export HOME=/home/nuaa/ZHY/3DPlanner
export GAZEBO_MASTER_URI=http://127.0.0.1:11355
mkdir -p /home/nuaa/ZHY/3DPlanner/logs/gazebo /home/nuaa/ZHY/3DPlanner/.gazebo

gazebo --verbose \
  /home/nuaa/ZHY/3DPlanner/install/uav_frontier_exploration_3d_ros2/share/uav_frontier_exploration_3d_ros2/worlds/frontier_test_with_uav_local.world \
  -s libgazebo_ros_init.so \
  -s libgazebo_ros_factory.so
