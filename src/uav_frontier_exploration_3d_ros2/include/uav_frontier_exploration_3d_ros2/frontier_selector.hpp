#pragma once

#include <optional>
#include <vector>

#include "uav_frontier_exploration_3d_ros2/types.hpp"

namespace uav_frontier_exploration_3d_ros2
{

class FrontierSelector
{
public:
  std::optional<FrontierCluster> selectBest(
    const std::vector<FrontierCluster> & clusters,
    const RobotState & robot_state,
    const ExplorerConfig & config) const;

private:
  static bool isInsideBounds(const FrontierPoint & point, const ExplorerConfig & config);
  static double distanceToRobot(const FrontierPoint & point, const RobotState & robot_state);
};

}  // namespace uav_frontier_exploration_3d_ros2
