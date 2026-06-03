# uav_frontier_exploration_3d_ros2

这是 https://github.com/larics/uav_frontier_exploration_3d 的 ROS2 Humble 原生移植版本，不是原始 ROS1 仓库。原始仓库保留在 `../uav_frontier_exploration_3d`，只作为源码参考。

## 当前实现状态

- 已实现 ROS2 / `ament_cmake` 工程骨架。
- 已实现 frontier detector MVP: 遍历 OctoMap free leaf，检查 6 邻域 unknown voxel。
- 已实现 clusterer MVP: 欧氏距离 BFS 聚类，替代原始 `mean_shift_clustering`。
- 已实现 selector MVP: 按信息增益、距离、高度差评分选择 best frontier。
- 已实现 ROS2 node: 订阅 OctoMap 和 odometry，发布 goal、global path、smoothed path、waypoint、marker、status。
- 已扩展为 frontier goal selector + 3D global path planner + path smoother + replan manager。
- 需要 Ubuntu 22.04 + ROS2 Humble 真机编译验证。

## 构建

```bash
mkdir -p /home/nuaa/ZHY/3DPlanner/src
cd /home/nuaa/ZHY/3DPlanner/src
# 将本包放在 src/uav_frontier_exploration_3d_ros2

cd /home/nuaa/ZHY/3DPlanner
source /opt/ros/humble/setup.bash
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install
```

## 运行

```bash
source /opt/ros/humble/setup.bash
source /home/nuaa/ZHY/3DPlanner/install/setup.bash
ros2 launch uav_frontier_exploration_3d_ros2 frontier_explorer.launch.py
```

自定义 topic:

```bash
ros2 launch uav_frontier_exploration_3d_ros2 frontier_explorer.launch.py \
  octomap_topic:=/octomap_binary \
  odom_topic:=/odom \
  use_sim_time:=false
```

## 输入 topic

| Topic | Type | 说明 |
|---|---|---|
| `/octomap_binary` | `octomap_msgs/msg/Octomap` | 建图模块或 adapter 输出的 3D occupancy map。 |
| `/odom` | `nav_msgs/msg/Odometry` | 定位模块输出的 UAV pose。 |

## 输出 topic

| Topic | Type | 说明 |
|---|---|---|
| `/exploration_goal` | `geometry_msgs/msg/PoseStamped` | best frontier goal，给 mission manager 或 global planner。 |
| `/global_path` | `nav_msgs/msg/Path` | Weighted A* 输出的 3D 全局路径。 |
| `/smoothed_path` | `nav_msgs/msg/Path` | line-of-sight shortcut 后的平滑路径。 |
| `/way_point` | `geometry_msgs/msg/PoseStamped` | 平滑路径上的下一 waypoint，给局部规划/控制接口。 |
| `/frontier_markers` | `visualization_msgs/msg/MarkerArray` | RViz2 可视化 frontier、cluster centroid、best frontier。 |
| `/planner_debug_markers` | `visualization_msgs/msg/MarkerArray` | RViz2 可视化路径点和失败 goal blacklist。 |
| `/planner_status` | `std_msgs/msg/String` | planner 状态。 |

## 参数

参数文件: `config/frontier_explorer.yaml`

关键参数:

- `map_frame`, `robot_frame`: 坐标系名称。
- `octomap_topic`, `odom_topic`: 输入 topic。
- `exploration_goal_topic`, `waypoint_topic`, `frontier_marker_topic`, `planner_status_topic`: 输出 topic。
- `global_path_topic`, `smoothed_path_topic`, `planner_debug_marker_topic`: 全局路径、平滑路径和调试 marker topic。
- `planning_rate_hz`: 规划频率。
- `voxel_resolution`: neighbor 检查步长，通常与 OctoMap resolution 一致。
- `frontier_cluster_distance`: BFS 聚类距离阈值。
- `frontier_min_cluster_size`: 最小 cluster 点数。
- `min_goal_distance`, `max_goal_distance`: goal 距离过滤。
- `information_gain_weight`, `distance_weight`, `height_weight`: 评分权重。
- `min_x/max_x/min_y/max_y/min_z/max_z`: 探索边界。
- `grid_resolution`: A* 网格分辨率。
- `safety_radius`: 基础避障安全半径。
- `heuristic_weight`: Weighted A* 启发式权重。
- `max_planning_time`: 单次规划最大时间。
- `max_expanded_nodes`: 单次规划最大扩展节点数。
- `goal_tolerance`: goal 到达容差。
- `allow_unknown_traversal`: 是否允许 A* 穿越 unknown voxel。
- `astar_neighbor_mode`: 6/18/26 邻域，默认 26。
- `enable_path_smoothing`: 是否启用 line-of-sight shortcut。
- `max_waypoint_spacing`: 平滑路径最大 waypoint 间距。
- `max_replan_failures`, `failed_goal_blacklist_radius`, `failed_goal_blacklist_timeout`: 不可达 frontier 黑名单参数。

## 后续 TODO

- 接入真实定位建图。
- 支持 `PointCloud2` 转 OctoMap。
- 增强 collision checking。
- 增强 information gain。
- 增强 kinodynamic feasibility。
- 增强 local planner / trajectory generation。
- 增强 exploration complete 判断。

## Quick Start

当前已验证:

```text
SMOKE_TEST_PASS
GOAL_PATH_FOUND
/fake_odom + /fake_octomap -> /global_path + /smoothed_path + /way_point
```

每次使用前加载环境:

```bash
cd /home/nuaa/ZHY/3DPlanner
source /opt/ros/humble/setup.bash
source install/setup.bash
export ROS_LOG_DIR=/home/nuaa/ZHY/3DPlanner/logs/ros
```

## Build

```bash
cd /home/nuaa/ZHY/3DPlanner
source /opt/ros/humble/setup.bash
colcon build --symlink-install --event-handlers console_direct+
source install/setup.bash
```

## Headless Smoke Test

直接运行 launch:

```bash
cd /home/nuaa/ZHY/3DPlanner
source /opt/ros/humble/setup.bash
source install/setup.bash
export ROS_LOG_DIR=/home/nuaa/ZHY/3DPlanner/logs/ros
timeout 12 ros2 launch uav_frontier_exploration_3d_ros2 smoke_test_frontier_explorer.launch.py
```

或使用脚本:

```bash
/home/nuaa/ZHY/3DPlanner/src/uav_frontier_exploration_3d_ros2/scripts/run_smoke_test.sh
```

通过时会看到:

```text
SMOKE_TEST_PASS
GOAL_PATH_FOUND frontiers=239 clusters=1 path_points=8 expanded_nodes=8
```

## RViz Smoke Test

```bash
cd /home/nuaa/ZHY/3DPlanner
source /opt/ros/humble/setup.bash
source install/setup.bash
export ROS_LOG_DIR=/home/nuaa/ZHY/3DPlanner/logs/ros
ros2 launch uav_frontier_exploration_3d_ros2 smoke_test_with_rviz.launch.py
```

或使用脚本:

```bash
/home/nuaa/ZHY/3DPlanner/src/uav_frontier_exploration_3d_ros2/scripts/run_smoke_test_with_rviz.sh
```

该 launch 启动 fake odom、fake octomap、planner 和 RViz，并加载:

```text
rviz/frontier_explorer_smoke.rviz
```

## Run Planner With Real Mapping

只启动 planner，等待真实 `/odom` 和 `/octomap_binary`:

```bash
cd /home/nuaa/ZHY/3DPlanner
source /opt/ros/humble/setup.bash
source install/setup.bash
export ROS_LOG_DIR=/home/nuaa/ZHY/3DPlanner/logs/ros
ros2 launch uav_frontier_exploration_3d_ros2 frontier_explorer.launch.py
```

或使用脚本:

```bash
/home/nuaa/ZHY/3DPlanner/src/uav_frontier_exploration_3d_ros2/scripts/run_planner_only.sh
```

真实系统需要提供:

| Topic | Type | Frame 建议 |
|---|---|---|
| `/odom` | `nav_msgs/msg/Odometry` | pose 位于 `map` 系，child frame 为 `base_link` |
| `/octomap_binary` | `octomap_msgs/msg/Octomap` | `header.frame_id = map` |

## Topics

查看运行状态:

```bash
/home/nuaa/ZHY/3DPlanner/src/uav_frontier_exploration_3d_ros2/scripts/check_runtime_topics.sh
```

常用 topic:

```bash
ros2 topic list
ros2 topic echo /planner_status --once
ros2 topic echo /global_path --once
ros2 topic echo /smoothed_path --once
ros2 topic echo /way_point --once
```

如果当前 ROS2 Python CLI topic echo 在本机环境中异常，可优先看 smoke launch 中 `smoke_test_monitor` 的 C++ 输出。

## Visualization

RViz Fixed Frame:

```text
map
```

显示项:

```text
TF
MarkerArray: /frontier_markers
MarkerArray: /planner_debug_markers
Path: /global_path
Path: /smoothed_path
Pose: /exploration_goal
Pose: /way_point
```

## Known Issues

- 当前执行环境中 `/home/nuaa/.ros/log` 可能只读，所以运行前设置:

```bash
export ROS_LOG_DIR=/home/nuaa/ZHY/3DPlanner/logs/ros
```

- 如果 RViz 因 GLX/OpenGL 问题打不开，可尝试:

```bash
export QT_QPA_PLATFORM=xcb
export QT_XCB_GL_INTEGRATION=none
export LIBGL_ALWAYS_SOFTWARE=1
rviz2
```

- 本包当前不接真实飞控；`/way_point`、`/global_path`、`/smoothed_path` 供后续局部规划或控制模块消费。
