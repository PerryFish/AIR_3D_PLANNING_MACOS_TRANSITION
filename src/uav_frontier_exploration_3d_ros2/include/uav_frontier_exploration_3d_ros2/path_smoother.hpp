#pragma once

#include <string>
#include <vector>

#include <nav_msgs/msg/path.hpp>
#include <rclcpp/time.hpp>

#include "uav_frontier_exploration_3d_ros2/occupancy_grid_3d.hpp"
#include "uav_frontier_exploration_3d_ros2/types.hpp"

namespace uav_frontier_exploration_3d_ros2
{

class PathSmoother
{
public:
  std::vector<PathPoint> smooth(
    const std::vector<PathPoint> & path,
    const OccupancyGrid3D & grid,
    const ExplorerConfig & config) const;

  nav_msgs::msg::Path toMessage(
    const std::vector<PathPoint> & path,
    const std::string & frame_id,
    const rclcpp::Time & stamp) const;

private:
  static bool hasLineOfSight(
    const PathPoint & from,
    const PathPoint & to,
    const OccupancyGrid3D & grid,
    const ExplorerConfig & config);

  static std::vector<PathPoint> enforceMaxSpacing(
    const std::vector<PathPoint> & path,
    double max_spacing);
};

}  // namespace uav_frontier_exploration_3d_ros2
