#include "uav_frontier_exploration_3d_ros2/frontier_explorer.hpp"

namespace uav_frontier_exploration_3d_ros2
{

ExplorerResult FrontierExplorer::plan(
  const octomap::OcTree & tree,
  const RobotState & robot_state,
  const ExplorerConfig & config) const
{
  ExplorerResult result;
  result.frontiers = detector_.detect(tree, config);
  result.clusters = clusterer_.cluster(result.frontiers, config);
  result.best_cluster = selector_.selectBest(result.clusters, robot_state, config);
  return result;
}

}  // namespace uav_frontier_exploration_3d_ros2
