# Gazebo Spawn Fix Report

## Test Time

2026-06-02 11:53-12:01 CST

## Original Errors

Gazebo dynamic spawn previously failed with:

```text
Service /spawn_entity unavailable. Was Gazebo started with GazeboRosFactory?
Spawn service failed. Exiting.
```

Gazebo GUI also used:

```text
gzclient --gui-client-plugin=libgazebo_ros_eol_gui.so
process has died, exit code -2
```

## Diagnosis Evidence

Gazebo Classic and ROS plugins exist:

```text
/usr/bin/gazebo
/usr/bin/gzserver
/usr/bin/gzclient
Gazebo 11.10.2
/opt/ros/humble/lib/libgazebo_ros_init.so
/opt/ros/humble/lib/libgazebo_ros_factory.so
/opt/ros/humble/lib/libgazebo_ros_force_system.so
/opt/ros/humble/lib/libgazebo_ros_eol_gui.so
```

The installed `gazebo_ros/gzserver.launch.py` builds plugin args using `-slibgazebo_ros_factory.so`. Manual testing with separated args worked better:

```bash
gzserver frontier_test.world -s libgazebo_ros_init.so -s libgazebo_ros_factory.so
```

With separated `-s` args and `GAZEBO_MASTER_URI=http://127.0.0.1:11346`, `/spawn_entity` appeared:

```text
/spawn_entity
gazebo_msgs/srv/SpawnEntity
```

Port 11346 later showed `Address already in use`, so the project launch was moved to `GAZEBO_MASTER_URI=http://127.0.0.1:11348`.

Dynamic spawn now sees the service, but in this environment `spawn_entity.py` can still hang waiting for the service call to complete. Therefore the stable GUI/RViz path uses a world file with the UAV model already embedded.

## Root Cause Judgment

- Gazebo ROS factory plugin is installed.
- The original launch path was fragile because the official Gazebo Classic launch generated `-slib...` plugin args and gzclient used `libgazebo_ros_eol_gui.so`.
- `/spawn_entity` unavailable was reproduced when gzserver failed to start or factory plugin was not exposed.
- Dynamic spawn from `spawn_entity.py` remains unstable in this local Gazebo session even after `/spawn_entity` appears.
- `gzclient` eol GUI plugin is avoided by launching plain `gzclient`.

## Changes Made

```text
launch/gazebo_frontier_smoke.launch.py
urdf/simple_uav.urdf
worlds/frontier_test_with_uav.world
scripts/cleanup_gazebo.sh
scripts/run_gazebo_frontier_gui.sh
scripts/run_gazebo_frontier_with_rviz.sh
```

Key launch changes:

```text
GAZEBO_MASTER_URI=http://127.0.0.1:11348
gzserver --verbose <world> -s libgazebo_ros_init.so -s libgazebo_ros_factory.so
gzclient
```

The GUI and Gazebo+RViz scripts now use:

```text
world_variant:=with_uav
spawn_uav:=false
```

This ensures Gazebo shows the UAV model without relying on dynamic spawn.

## Verification Results

Build passed:

```text
colcon build --symlink-install --event-handlers console_direct+
Summary: 1 package finished
```

Original smoke test still passed:

```text
SMOKE_TEST_PASS
GOAL_PATH_FOUND frontiers=239 clusters=1 path_points=8 expanded_nodes=8
```

Gazebo fallback world headless passed:

```text
Connected to gazebo master @ http://127.0.0.1:11348
GAZEBO_SMOKE_TEST_PASS
GOAL_PATH_FOUND frontiers=310 clusters=1 path_points=10 expanded_nodes=10
```

Spawn service appears in spawn mode:

```text
/spawn_entity
gazebo_msgs/srv/SpawnEntity
```

Dynamic UAV spawn is not used as the default because the service call did not complete within the observed timeout window. The fallback world provides a stable visible UAV.

## Final Commands

Clean only this Gazebo test:

```bash
/home/nuaa/ZHY/3DPlanner/src/uav_frontier_exploration_3d_ros2/scripts/cleanup_gazebo.sh
```

Algorithm smoke:

```bash
/home/nuaa/ZHY/3DPlanner/src/uav_frontier_exploration_3d_ros2/scripts/run_smoke_test.sh
```

Gazebo headless with dynamic spawn service available:

```bash
ros2 launch uav_frontier_exploration_3d_ros2 gazebo_frontier_smoke.launch.py gui:=false rviz:=false world_variant:=plain spawn_uav:=true
```

Gazebo headless stable fallback with built-in UAV:

```bash
ros2 launch uav_frontier_exploration_3d_ros2 gazebo_frontier_smoke.launch.py gui:=false rviz:=false world_variant:=with_uav spawn_uav:=false
```

Gazebo GUI stable fallback:

```bash
/home/nuaa/ZHY/3DPlanner/src/uav_frontier_exploration_3d_ros2/scripts/run_gazebo_frontier_gui.sh
```

Gazebo + RViz stable fallback:

```bash
/home/nuaa/ZHY/3DPlanner/src/uav_frontier_exploration_3d_ros2/scripts/run_gazebo_frontier_with_rviz.sh
```
