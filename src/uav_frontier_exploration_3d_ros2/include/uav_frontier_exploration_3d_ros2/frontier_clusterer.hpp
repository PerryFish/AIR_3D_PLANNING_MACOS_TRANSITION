#pragma once

#include <vector>

#include "uav_frontier_exploration_3d_ros2/types.hpp"

namespace uav_frontier_exploration_3d_ros2
{

class FrontierClusterer
{
public:
  std::vector<FrontierCluster> cluster(
    const std::vector<FrontierPoint> & points,
    const ExplorerConfig & config) const;

private:
  static double distance(const FrontierPoint & a, const FrontierPoint & b);
  static FrontierPoint centroidOf(const std::vector<FrontierPoint> & points);
};

}  // namespace uav_frontier_exploration_3d_ros2
