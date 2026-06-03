#include "uav_frontier_exploration_3d_ros2/occupancy_grid_3d.hpp"

#include <algorithm>
#include <cmath>

namespace uav_frontier_exploration_3d_ros2
{

OccupancyGrid3D::OccupancyGrid3D(const octomap::OcTree & tree, const ExplorerConfig & config)
: tree_(std::make_shared<octomap::OcTree>(tree)),
  config_(config),
  resolution_(config.grid_resolution > 0.0 ? config.grid_resolution : tree.getResolution())
{
}

bool OccupancyGrid3D::isOccupied(double x, double y, double z) const
{
  const auto * node = tree_->search(x, y, z);
  return node != nullptr && tree_->isNodeOccupied(node);
}

bool OccupancyGrid3D::isFree(double x, double y, double z) const
{
  const auto * node = tree_->search(x, y, z);
  return node != nullptr && !tree_->isNodeOccupied(node);
}

bool OccupancyGrid3D::isUnknown(double x, double y, double z) const
{
  return tree_->search(x, y, z) == nullptr;
}

bool OccupancyGrid3D::isInBounds(double x, double y, double z) const
{
  return x >= config_.min_x && x <= config_.max_x &&
         y >= config_.min_y && y <= config_.max_y &&
         z >= config_.min_z && z <= config_.max_z;
}

bool OccupancyGrid3D::isStateValid(double x, double y, double z, double safety_radius) const
{
  if (!isInBounds(x, y, z)) {
    return false;
  }
  if (isOccupied(x, y, z)) {
    return false;
  }
  if (!config_.allow_unknown_traversal && isUnknown(x, y, z)) {
    return false;
  }

  const int radius_cells = static_cast<int>(std::ceil(std::max(0.0, safety_radius) / resolution_));
  for (int ix = -radius_cells; ix <= radius_cells; ++ix) {
    for (int iy = -radius_cells; iy <= radius_cells; ++iy) {
      for (int iz = -radius_cells; iz <= radius_cells; ++iz) {
        const double dx = ix * resolution_;
        const double dy = iy * resolution_;
        const double dz = iz * resolution_;
        if (std::sqrt(dx * dx + dy * dy + dz * dz) > safety_radius) {
          continue;
        }
        if (isOccupied(x + dx, y + dy, z + dz)) {
          return false;
        }
      }
    }
  }

  return true;
}

}  // namespace uav_frontier_exploration_3d_ros2
