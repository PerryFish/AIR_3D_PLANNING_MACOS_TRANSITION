#pragma once

#include <optional>
#include <vector>

#include <octomap/OcTree.h>

#include "uav_frontier_exploration_3d_ros2/frontier_clusterer.hpp"
#include "uav_frontier_exploration_3d_ros2/frontier_detector.hpp"
#include "uav_frontier_exploration_3d_ros2/frontier_selector.hpp"
#include "uav_frontier_exploration_3d_ros2/types.hpp"

namespace uav_frontier_exploration_3d_ros2
{

struct ExplorerResult
{
  std::vector<FrontierPoint> frontiers;
  std::vector<FrontierCluster> clusters;
  std::optional<FrontierCluster> best_cluster;
};

class FrontierExplorer
{
public:
  ExplorerResult plan(
    const octomap::OcTree & tree,
    const RobotState & robot_state,
    const ExplorerConfig & config) const;

private:
  FrontierDetector detector_;
  FrontierClusterer clusterer_;
  FrontierSelector selector_;
};

}  // namespace uav_frontier_exploration_3d_ros2
