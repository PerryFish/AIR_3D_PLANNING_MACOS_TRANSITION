#pragma once

#include <memory>

#include <octomap/OcTree.h>

#include "uav_frontier_exploration_3d_ros2/types.hpp"

namespace uav_frontier_exploration_3d_ros2
{

class OccupancyGrid3D
{
public:
  OccupancyGrid3D(const octomap::OcTree & tree, const ExplorerConfig & config);

  bool isOccupied(double x, double y, double z) const;
  bool isFree(double x, double y, double z) const;
  bool isUnknown(double x, double y, double z) const;
  bool isInBounds(double x, double y, double z) const;
  bool isStateValid(double x, double y, double z, double safety_radius) const;

  double resolution() const { return resolution_; }
  const ExplorerConfig & config() const { return config_; }

private:
  std::shared_ptr<const octomap::OcTree> tree_;
  ExplorerConfig config_;
  double resolution_;
};

}  // namespace uav_frontier_exploration_3d_ros2
