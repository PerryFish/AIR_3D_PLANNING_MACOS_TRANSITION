#include "uav_frontier_exploration_3d_ros2/global_planner_3d.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <queue>
#include <string>
#include <unordered_map>

namespace uav_frontier_exploration_3d_ros2
{
namespace
{

struct GridIndexHasher
{
  std::size_t operator()(const GlobalPlanner3D::GridIndex & index) const
  {
    const auto hx = std::hash<int>{}(index.x);
    const auto hy = std::hash<int>{}(index.y);
    const auto hz = std::hash<int>{}(index.z);
    return hx ^ (hy << 1) ^ (hz << 2);
  }
};

struct QueueNode
{
  GlobalPlanner3D::GridIndex index;
  double f_score;
  double g_score;
};

struct QueueNodeCompare
{
  bool operator()(const QueueNode & a, const QueueNode & b) const
  {
    return a.f_score > b.f_score;
  }
};

double pointDistance(const PathPoint & a, const PathPoint & b)
{
  const double dx = a.x - b.x;
  const double dy = a.y - b.y;
  const double dz = a.z - b.z;
  return std::sqrt(dx * dx + dy * dy + dz * dz);
}

}  // namespace

PlanningResult GlobalPlanner3D::plan(
  const OccupancyGrid3D & grid,
  const PathPoint & start,
  const PathPoint & goal,
  const ExplorerConfig & config) const
{
  PlanningResult result;
  result.success = false;
  result.expanded_nodes = 0;

  if (!grid.isStateValid(start.x, start.y, start.z, config.safety_radius)) {
    result.failure_reason = "START_STATE_INVALID";
    return result;
  }

  PathPoint adjusted_goal = goal;
  if (!grid.isStateValid(goal.x, goal.y, goal.z, config.safety_radius)) {
    if (!findNearestValidGoal(grid, goal, config, adjusted_goal)) {
      result.failure_reason = "GOAL_STATE_INVALID";
      return result;
    }
  }

  const double resolution = config.grid_resolution > 0.0 ? config.grid_resolution : grid.resolution();
  const GridIndex start_index = worldToGrid(start, resolution);
  const GridIndex goal_index = worldToGrid(adjusted_goal, resolution);
  const auto neighbor_offsets = neighborsForMode(config.astar_neighbor_mode);
  const auto start_time = std::chrono::steady_clock::now();
  const auto max_duration = std::chrono::duration<double>(config.max_planning_time);

  std::priority_queue<QueueNode, std::vector<QueueNode>, QueueNodeCompare> open_set;
  std::unordered_map<GridIndex, double, GridIndexHasher> g_score;
  std::unordered_map<GridIndex, GridIndex, GridIndexHasher> came_from;

  g_score[start_index] = 0.0;
  open_set.push(QueueNode{
    start_index,
    config.heuristic_weight * heuristic(start_index, goal_index, resolution),
    0.0});

  GridIndex reached_index = start_index;
  bool reached = false;

  while (!open_set.empty()) {
    if (std::chrono::steady_clock::now() - start_time > max_duration) {
      result.failure_reason = "MAX_PLANNING_TIME_EXCEEDED";
      return result;
    }
    if (result.expanded_nodes >= config.max_expanded_nodes) {
      result.failure_reason = "MAX_EXPANDED_NODES_EXCEEDED";
      return result;
    }

    const QueueNode current = open_set.top();
    open_set.pop();

    const auto current_g = g_score.find(current.index);
    if (current_g != g_score.end() && current.g_score > current_g->second) {
      continue;
    }

    ++result.expanded_nodes;
    const PathPoint current_point = gridToWorld(current.index, resolution);
    if (isGoalReached(current_point, adjusted_goal, config.goal_tolerance)) {
      reached_index = current.index;
      reached = true;
      break;
    }

    for (const auto & offset : neighbor_offsets) {
      const GridIndex neighbor{
        current.index.x + offset.x,
        current.index.y + offset.y,
        current.index.z + offset.z};
      const PathPoint neighbor_point = gridToWorld(neighbor, resolution);

      if (!grid.isStateValid(
          neighbor_point.x, neighbor_point.y, neighbor_point.z, config.safety_radius))
      {
        continue;
      }

      const double tentative_g =
        current.g_score + heuristic(current.index, neighbor, resolution);
      const auto previous_g = g_score.find(neighbor);
      if (previous_g != g_score.end() && tentative_g >= previous_g->second) {
        continue;
      }

      came_from[neighbor] = current.index;
      g_score[neighbor] = tentative_g;
      const double f_score =
        tentative_g + config.heuristic_weight * heuristic(neighbor, goal_index, resolution);
      open_set.push(QueueNode{neighbor, f_score, tentative_g});
    }
  }

  if (!reached) {
    result.failure_reason = "NO_PATH_FOUND";
    return result;
  }

  std::vector<PathPoint> reversed_path;
  GridIndex current = reached_index;
  reversed_path.push_back(gridToWorld(current, resolution));
  while (!(current == start_index)) {
    const auto parent = came_from.find(current);
    if (parent == came_from.end()) {
      result.failure_reason = "PATH_RECONSTRUCTION_FAILED";
      return result;
    }
    current = parent->second;
    reversed_path.push_back(gridToWorld(current, resolution));
  }

  std::reverse(reversed_path.begin(), reversed_path.end());
  reversed_path.front() = start;
  if (pointDistance(reversed_path.back(), adjusted_goal) <= config.goal_tolerance) {
    reversed_path.back() = adjusted_goal;
  }

  result.success = true;
  result.path = reversed_path;
  result.failure_reason.clear();
  return result;
}

GlobalPlanner3D::GridIndex GlobalPlanner3D::worldToGrid(const PathPoint & point, double resolution)
{
  return GridIndex{
    static_cast<int>(std::llround(point.x / resolution)),
    static_cast<int>(std::llround(point.y / resolution)),
    static_cast<int>(std::llround(point.z / resolution))};
}

PathPoint GlobalPlanner3D::gridToWorld(const GridIndex & index, double resolution)
{
  return PathPoint{
    index.x * resolution,
    index.y * resolution,
    index.z * resolution};
}

double GlobalPlanner3D::heuristic(const GridIndex & a, const GridIndex & b, double resolution)
{
  const double dx = static_cast<double>(a.x - b.x) * resolution;
  const double dy = static_cast<double>(a.y - b.y) * resolution;
  const double dz = static_cast<double>(a.z - b.z) * resolution;
  return std::sqrt(dx * dx + dy * dy + dz * dz);
}

std::vector<GlobalPlanner3D::GridIndex> GlobalPlanner3D::neighborsForMode(int mode)
{
  std::vector<GridIndex> neighbors;
  for (int x = -1; x <= 1; ++x) {
    for (int y = -1; y <= 1; ++y) {
      for (int z = -1; z <= 1; ++z) {
        if (x == 0 && y == 0 && z == 0) {
          continue;
        }
        const int non_zero = (x != 0) + (y != 0) + (z != 0);
        if (mode <= 6 && non_zero > 1) {
          continue;
        }
        if (mode <= 18 && non_zero > 2) {
          continue;
        }
        neighbors.push_back(GridIndex{x, y, z});
      }
    }
  }
  return neighbors;
}

bool GlobalPlanner3D::isGoalReached(const PathPoint & point, const PathPoint & goal, double tolerance)
{
  return pointDistance(point, goal) <= tolerance;
}

bool GlobalPlanner3D::findNearestValidGoal(
  const OccupancyGrid3D & grid,
  const PathPoint & requested_goal,
  const ExplorerConfig & config,
  PathPoint & adjusted_goal)
{
  const double resolution = config.grid_resolution > 0.0 ? config.grid_resolution : grid.resolution();
  const int max_radius_cells = static_cast<int>(std::ceil(config.goal_tolerance * 3.0 / resolution));

  for (int radius = 1; radius <= std::max(1, max_radius_cells); ++radius) {
    for (int ix = -radius; ix <= radius; ++ix) {
      for (int iy = -radius; iy <= radius; ++iy) {
        for (int iz = -radius; iz <= radius; ++iz) {
          if (std::max({std::abs(ix), std::abs(iy), std::abs(iz)}) != radius) {
            continue;
          }
          const PathPoint candidate{
            requested_goal.x + ix * resolution,
            requested_goal.y + iy * resolution,
            requested_goal.z + iz * resolution};
          if (grid.isStateValid(candidate.x, candidate.y, candidate.z, config.safety_radius)) {
            adjusted_goal = candidate;
            return true;
          }
        }
      }
    }
  }

  return false;
}

}  // namespace uav_frontier_exploration_3d_ros2
