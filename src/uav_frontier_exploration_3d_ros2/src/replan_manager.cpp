#include "uav_frontier_exploration_3d_ros2/replan_manager.hpp"

#include <cmath>

namespace uav_frontier_exploration_3d_ros2
{

void ReplanManager::markGoalFailed(const FrontierPoint & goal, const ExplorerConfig &)
{
  failed_goals_.push_back(FailedGoal{goal, std::chrono::steady_clock::now()});
  ++consecutive_failures_;
}

bool ReplanManager::isGoalBlacklisted(const FrontierPoint & goal, const ExplorerConfig & config) const
{
  for (const auto & failed_goal : failed_goals_) {
    if (isExpired(failed_goal, config)) {
      continue;
    }
    if (distance(goal, failed_goal.goal) <= config.failed_goal_blacklist_radius) {
      return true;
    }
  }
  return false;
}

bool ReplanManager::noReachableFrontier(const ExplorerConfig & config) const
{
  return consecutive_failures_ >= config.max_replan_failures;
}

void ReplanManager::resetConsecutiveFailures()
{
  consecutive_failures_ = 0;
}

std::vector<FrontierPoint> ReplanManager::failedGoals(const ExplorerConfig & config) const
{
  std::vector<FrontierPoint> goals;
  for (const auto & failed_goal : failed_goals_) {
    if (!isExpired(failed_goal, config)) {
      goals.push_back(failed_goal.goal);
    }
  }
  return goals;
}

double ReplanManager::distance(const FrontierPoint & a, const FrontierPoint & b)
{
  const double dx = a.x - b.x;
  const double dy = a.y - b.y;
  const double dz = a.z - b.z;
  return std::sqrt(dx * dx + dy * dy + dz * dz);
}

bool ReplanManager::isExpired(const FailedGoal & failed_goal, const ExplorerConfig & config) const
{
  const auto age = std::chrono::steady_clock::now() - failed_goal.time;
  return age > std::chrono::duration<double>(config.failed_goal_blacklist_timeout);
}

}  // namespace uav_frontier_exploration_3d_ros2
