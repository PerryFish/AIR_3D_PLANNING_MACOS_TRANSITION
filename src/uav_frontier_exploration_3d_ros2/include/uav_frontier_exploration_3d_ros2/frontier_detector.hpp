#pragma once

#include <vector>

#include <octomap/OcTree.h>

#include "uav_frontier_exploration_3d_ros2/types.hpp"

namespace uav_frontier_exploration_3d_ros2
{

class FrontierDetector
{
public:
  std::vector<FrontierPoint> detect(
    const octomap::OcTree & tree,
    const ExplorerConfig & config) const;

private:
  static bool isInsideBounds(const FrontierPoint & point, const ExplorerConfig & config);
  static int countUnknownNeighbors(
    const octomap::OcTree & tree,
    const octomap::point3d & point,
    double resolution);
};

}  // namespace uav_frontier_exploration_3d_ros2
