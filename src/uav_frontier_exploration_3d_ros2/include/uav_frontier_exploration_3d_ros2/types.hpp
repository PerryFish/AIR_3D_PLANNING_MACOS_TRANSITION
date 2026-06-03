#pragma once

#include <string>
#include <vector>

namespace uav_frontier_exploration_3d_ros2
{

struct FrontierPoint
{
  double x;
  double y;
  double z;
  double information_gain;
};

struct FrontierCluster
{
  std::vector<FrontierPoint> points;
  FrontierPoint centroid;
  double score;
};

struct RobotState
{
  double x;
  double y;
  double z;
  bool valid;
};

struct ExplorerConfig
{
  std::string map_frame;
  std::string robot_frame;
  double planning_rate_hz;
  double voxel_resolution;
  double frontier_cluster_distance;
  int frontier_min_cluster_size;
  double min_goal_distance;
  double max_goal_distance;
  double information_gain_weight;
  double distance_weight;
  double height_weight;
  double sensor_range;
  double min_x;
  double max_x;
  double min_y;
  double max_y;
  double min_z;
  double max_z;
  double grid_resolution;
  double safety_radius;
  double heuristic_weight;
  double max_planning_time;
  int max_expanded_nodes;
  double goal_tolerance;
  bool allow_unknown_traversal;
  int astar_neighbor_mode;
  bool enable_path_smoothing;
  double max_waypoint_spacing;
  int max_replan_failures;
  double failed_goal_blacklist_radius;
  double failed_goal_blacklist_timeout;
};

struct PathPoint
{
  double x;
  double y;
  double z;
};

struct PlanningResult
{
  bool success;
  std::vector<PathPoint> path;
  std::string failure_reason;
  int expanded_nodes;
};

}  // namespace uav_frontier_exploration_3d_ros2
