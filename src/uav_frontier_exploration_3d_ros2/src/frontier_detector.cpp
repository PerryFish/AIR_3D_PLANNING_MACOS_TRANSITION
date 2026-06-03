#include "uav_frontier_exploration_3d_ros2/frontier_detector.hpp"

#include <array>

namespace uav_frontier_exploration_3d_ros2
{

std::vector<FrontierPoint> FrontierDetector::detect(
  const octomap::OcTree & tree,
  const ExplorerConfig & config) const
{
  std::vector<FrontierPoint> frontiers;
  const double resolution = config.voxel_resolution > 0.0 ? config.voxel_resolution : tree.getResolution();

  for (auto it = tree.begin_leafs(), end = tree.end_leafs(); it != end; ++it) {
    if (tree.isNodeOccupied(*it)) {
      continue;
    }

    FrontierPoint point{it.getX(), it.getY(), it.getZ(), 0.0};
    if (!isInsideBounds(point, config)) {
      continue;
    }

    const int unknown_neighbors = countUnknownNeighbors(
      tree, octomap::point3d(point.x, point.y, point.z), resolution);
    if (unknown_neighbors <= 0) {
      continue;
    }

    point.information_gain = static_cast<double>(unknown_neighbors);
    frontiers.push_back(point);
  }

  return frontiers;
}

bool FrontierDetector::isInsideBounds(const FrontierPoint & point, const ExplorerConfig & config)
{
  return point.x >= config.min_x && point.x <= config.max_x &&
         point.y >= config.min_y && point.y <= config.max_y &&
         point.z >= config.min_z && point.z <= config.max_z;
}

int FrontierDetector::countUnknownNeighbors(
  const octomap::OcTree & tree,
  const octomap::point3d & point,
  double resolution)
{
  static constexpr std::array<std::array<int, 3>, 6> kNeighborOffsets{{
    {{1, 0, 0}},
    {{-1, 0, 0}},
    {{0, 1, 0}},
    {{0, -1, 0}},
    {{0, 0, 1}},
    {{0, 0, -1}},
  }};

  int unknown_neighbors = 0;
  for (const auto & offset : kNeighborOffsets) {
    const octomap::point3d neighbor(
      point.x() + offset[0] * resolution,
      point.y() + offset[1] * resolution,
      point.z() + offset[2] * resolution);
    if (tree.search(neighbor) == nullptr) {
      ++unknown_neighbors;
    }
  }
  return unknown_neighbors;
}

}  // namespace uav_frontier_exploration_3d_ros2
