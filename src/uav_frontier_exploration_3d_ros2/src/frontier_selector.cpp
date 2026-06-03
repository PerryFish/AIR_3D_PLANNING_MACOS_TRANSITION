#include "uav_frontier_exploration_3d_ros2/frontier_selector.hpp"

#include <cmath>
#include <limits>

namespace uav_frontier_exploration_3d_ros2
{

std::optional<FrontierCluster> FrontierSelector::selectBest(
  const std::vector<FrontierCluster> & clusters,
  const RobotState & robot_state,
  const ExplorerConfig & config) const
{
  if (!robot_state.valid) {
    return std::nullopt;
  }

  std::optional<FrontierCluster> best;
  double best_score = -std::numeric_limits<double>::infinity();

  for (auto cluster : clusters) {
    if (!isInsideBounds(cluster.centroid, config)) {
      continue;
    }

    const double distance = distanceToRobot(cluster.centroid, robot_state);
    if (distance < config.min_goal_distance || distance > config.max_goal_distance) {
      continue;
    }

    const double height_delta = std::abs(cluster.centroid.z - robot_state.z);
    cluster.score =
      config.information_gain_weight * cluster.centroid.information_gain -
      config.distance_weight * distance -
      config.height_weight * height_delta;

    if (cluster.score > best_score) {
      best_score = cluster.score;
      best = cluster;
    }
  }

  return best;
}

bool FrontierSelector::isInsideBounds(const FrontierPoint & point, const ExplorerConfig & config)
{
  return point.x >= config.min_x && point.x <= config.max_x &&
         point.y >= config.min_y && point.y <= config.max_y &&
         point.z >= config.min_z && point.z <= config.max_z;
}

double FrontierSelector::distanceToRobot(const FrontierPoint & point, const RobotState & robot_state)
{
  const double dx = point.x - robot_state.x;
  const double dy = point.y - robot_state.y;
  const double dz = point.z - robot_state.z;
  return std::sqrt(dx * dx + dy * dy + dz * dz);
}

}  // namespace uav_frontier_exploration_3d_ros2
