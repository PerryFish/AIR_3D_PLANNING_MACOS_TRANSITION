#include "uav_frontier_exploration_3d_ros2/frontier_clusterer.hpp"

#include <cmath>
#include <queue>

namespace uav_frontier_exploration_3d_ros2
{

std::vector<FrontierCluster> FrontierClusterer::cluster(
  const std::vector<FrontierPoint> & points,
  const ExplorerConfig & config) const
{
  std::vector<FrontierCluster> clusters;
  std::vector<bool> visited(points.size(), false);

  for (std::size_t start = 0; start < points.size(); ++start) {
    if (visited[start]) {
      continue;
    }

    std::vector<FrontierPoint> cluster_points;
    std::queue<std::size_t> frontier;
    frontier.push(start);
    visited[start] = true;

    while (!frontier.empty()) {
      const auto current = frontier.front();
      frontier.pop();
      cluster_points.push_back(points[current]);

      for (std::size_t candidate = 0; candidate < points.size(); ++candidate) {
        if (visited[candidate]) {
          continue;
        }
        if (distance(points[current], points[candidate]) <= config.frontier_cluster_distance) {
          visited[candidate] = true;
          frontier.push(candidate);
        }
      }
    }

    if (static_cast<int>(cluster_points.size()) < config.frontier_min_cluster_size) {
      continue;
    }

    FrontierCluster cluster;
    cluster.points = cluster_points;
    cluster.centroid = centroidOf(cluster_points);
    cluster.score = 0.0;
    clusters.push_back(cluster);
  }

  return clusters;
}

double FrontierClusterer::distance(const FrontierPoint & a, const FrontierPoint & b)
{
  const double dx = a.x - b.x;
  const double dy = a.y - b.y;
  const double dz = a.z - b.z;
  return std::sqrt(dx * dx + dy * dy + dz * dz);
}

FrontierPoint FrontierClusterer::centroidOf(const std::vector<FrontierPoint> & points)
{
  FrontierPoint centroid{0.0, 0.0, 0.0, 0.0};
  if (points.empty()) {
    return centroid;
  }

  for (const auto & point : points) {
    centroid.x += point.x;
    centroid.y += point.y;
    centroid.z += point.z;
    centroid.information_gain += point.information_gain;
  }

  const auto count = static_cast<double>(points.size());
  centroid.x /= count;
  centroid.y /= count;
  centroid.z /= count;
  return centroid;
}

}  // namespace uav_frontier_exploration_3d_ros2
