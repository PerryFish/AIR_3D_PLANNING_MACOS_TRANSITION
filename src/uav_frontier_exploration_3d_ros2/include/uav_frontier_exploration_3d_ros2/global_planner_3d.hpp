#pragma once

#include <vector>

#include "uav_frontier_exploration_3d_ros2/occupancy_grid_3d.hpp"
#include "uav_frontier_exploration_3d_ros2/types.hpp"

namespace uav_frontier_exploration_3d_ros2
{

class GlobalPlanner3D
{
public:
  PlanningResult plan(
    const OccupancyGrid3D & grid,
    const PathPoint & start,
    const PathPoint & goal,
    const ExplorerConfig & config) const;

  struct GridIndex
  {
    int x;
    int y;
    int z;

    bool operator==(const GridIndex & other) const
    {
      return x == other.x && y == other.y && z == other.z;
    }
  };

private:
  static GridIndex worldToGrid(const PathPoint & point, double resolution);
  static PathPoint gridToWorld(const GridIndex & index, double resolution);
  static double heuristic(const GridIndex & a, const GridIndex & b, double resolution);
  static std::vector<GridIndex> neighborsForMode(int mode);
  static bool isGoalReached(const PathPoint & point, const PathPoint & goal, double tolerance);
  static bool findNearestValidGoal(
    const OccupancyGrid3D & grid,
    const PathPoint & requested_goal,
    const ExplorerConfig & config,
    PathPoint & adjusted_goal);
};

}  // namespace uav_frontier_exploration_3d_ros2
