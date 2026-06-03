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

timeout 90 ros2 launch uav_frontier_exploration_3d_ros2 gazebo_frontier_smoke.launch.py \
  gui:=false \
  rviz:=false \
  world_variant:=local_with_uav \
  spawn_uav:=false \
  follow_path:=true \
  publish_fake_odom:=false \
  monitor:=true
