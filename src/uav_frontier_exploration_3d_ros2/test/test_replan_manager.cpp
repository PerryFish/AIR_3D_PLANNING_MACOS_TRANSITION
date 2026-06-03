#include <cassert>
#include <iostream>

#include "uav_frontier_exploration_3d_ros2/replan_manager.hpp"

int main()
{
  using uav_frontier_exploration_3d_ros2::ExplorerConfig;
  using uav_frontier_exploration_3d_ros2::FrontierPoint;
  using uav_frontier_exploration_3d_ros2::ReplanManager;

  ExplorerConfig config;
  config.failed_goal_blacklist_radius = 1.0;
  config.failed_goal_blacklist_timeout = 30.0;
  config.max_replan_failures = 2;

  ReplanManager manager;
  manager.markGoalFailed(FrontierPoint{1.0, 2.0, 3.0, 0.0}, config);

  assert(manager.isGoalBlacklisted(FrontierPoint{1.5, 2.0, 3.0, 0.0}, config));
  assert(!manager.isGoalBlacklisted(FrontierPoint{3.0, 2.0, 3.0, 0.0}, config));
  assert(!manager.noReachableFrontier(config));

  manager.markGoalFailed(FrontierPoint{5.0, 2.0, 3.0, 0.0}, config);
  assert(manager.noReachableFrontier(config));

  manager.resetConsecutiveFailures();
  assert(!manager.noReachableFrontier(config));

  std::cout << "test_replan_manager passed" << std::endl;
  return 0;
}
