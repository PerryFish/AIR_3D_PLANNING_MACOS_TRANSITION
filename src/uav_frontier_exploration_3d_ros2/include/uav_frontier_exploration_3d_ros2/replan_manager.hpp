#pragma once

#include <chrono>
#include <vector>

#include "uav_frontier_exploration_3d_ros2/types.hpp"

namespace uav_frontier_exploration_3d_ros2
{

class ReplanManager
{
public:
  void markGoalFailed(const FrontierPoint & goal, const ExplorerConfig & config);
  bool isGoalBlacklisted(const FrontierPoint & goal, const ExplorerConfig & config) const;
  bool noReachableFrontier(const ExplorerConfig & config) const;
  void resetConsecutiveFailures();
  int consecutiveFailures() const { return consecutive_failures_; }
  std::vector<FrontierPoint> failedGoals(const ExplorerConfig & config) const;

private:
  struct FailedGoal
  {
    FrontierPoint goal;
    std::chrono::steady_clock::time_point time;
  };

  static double distance(const FrontierPoint & a, const FrontierPoint & b);
  bool isExpired(const FailedGoal & failed_goal, const ExplorerConfig & config) const;

  std::vector<FailedGoal> failed_goals_;
  int consecutive_failures_{0};
};

}  // namespace uav_frontier_exploration_3d_ros2
