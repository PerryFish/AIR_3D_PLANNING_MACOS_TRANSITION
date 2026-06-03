#include <cassert>
#include <cmath>
#include <iostream>
#include <vector>

#include "uav_frontier_exploration_3d_ros2/frontier_clusterer.hpp"

namespace
{

uav_frontier_exploration_3d_ros2::ExplorerConfig testConfig()
{
  uav_frontier_exploration_3d_ros2::ExplorerConfig config;
  config.frontier_cluster_distance = 1.0;
  config.frontier_min_cluster_size = 2;
  return config;
}

void assertNear(double actual, double expected)
{
  assert(std::fabs(actual - expected) < 1e-6);
}

void clustersNearbyPointsAndDropsSmallClusters()
{
  using uav_frontier_exploration_3d_ros2::FrontierClusterer;
  using uav_frontier_exploration_3d_ros2::FrontierPoint;

  const std::vector<FrontierPoint> points{
    {0.0, 0.0, 1.0, 2.0},
    {0.4, 0.0, 1.0, 4.0},
    {8.0, 0.0, 1.0, 9.0},
  };

  const auto clusters = FrontierClusterer().cluster(points, testConfig());

  assert(clusters.size() == 1);
  assert(clusters.front().points.size() == 2);
  assertNear(clusters.front().centroid.x, 0.2);
  assertNear(clusters.front().centroid.y, 0.0);
  assertNear(clusters.front().centroid.z, 1.0);
  assertNear(clusters.front().centroid.information_gain, 6.0);
}

}  // namespace

int main()
{
  clustersNearbyPointsAndDropsSmallClusters();
  std::cout << "test_frontier_clusterer passed" << std::endl;
  return 0;
}
