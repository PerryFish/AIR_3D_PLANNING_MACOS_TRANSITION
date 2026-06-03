#!/usr/bin/env bash
set -e

cd /home/nuaa/ZHY/3DPlanner
source /opt/ros/humble/setup.bash
source install/setup.bash

export ROS_LOG_DIR=/home/nuaa/ZHY/3DPlanner/logs/ros

# Keep normal desktop DISPLAY/XAUTHORITY/GLX settings. Do not force software rendering.
export QT_X11_NO_MITSHM=${QT_X11_NO_MITSHM:-1}

ros2 launch uav_frontier_exploration_3d_ros2 smoke_test_with_rviz.launch.py
