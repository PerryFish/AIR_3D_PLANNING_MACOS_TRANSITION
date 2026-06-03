#include "uav_frontier_exploration_3d_ros2/path_smoother.hpp"

#include <algorithm>
#include <cmath>

#include <geometry_msgs/msg/pose_stamped.hpp>

namespace uav_frontier_exploration_3d_ros2
{
namespace
{

double distance(const PathPoint & a, const PathPoint & b)
{
  const double dx = a.x - b.x;
  const double dy = a.y - b.y;
  const double dz = a.z - b.z;
  return std::sqrt(dx * dx + dy * dy + dz * dz);
}

}  // namespace

std::vector<PathPoint> PathSmoother::smooth(
  const std::vector<PathPoint> & path,
  const OccupancyGrid3D & grid,
  const ExplorerConfig & config) const
{
  if (path.size() <= 2 || !config.enable_path_smoothing) {
    return enforceMaxSpacing(path, config.max_waypoint_spacing);
  }

  std::vector<PathPoint> shortcut_path;
  std::size_t anchor = 0;
  shortcut_path.push_back(path.front());

  while (anchor < path.size() - 1) {
    std::size_t next = path.size() - 1;
    while (next > anchor + 1) {
      if (hasLineOfSight(path[anchor], path[next], grid, config)) {
        break;
      }
      --next;
    }

    shortcut_path.push_back(path[next]);
    anchor = next;
  }

  return enforceMaxSpacing(shortcut_path, config.max_waypoint_spacing);
}

nav_msgs::msg::Path PathSmoother::toMessage(
  const std::vector<PathPoint> & path,
  const std::string & frame_id,
  const rclcpp::Time & stamp) const
{
  nav_msgs::msg::Path msg;
  msg.header.frame_id = frame_id;
  msg.header.stamp = stamp;

  for (const auto & point : path) {
    geometry_msgs::msg::PoseStamped pose;
    pose.header = msg.header;
    pose.pose.position.x = point.x;
    pose.pose.position.y = point.y;
    pose.pose.position.z = point.z;
    pose.pose.orientation.w = 1.0;
    msg.poses.push_back(pose);
  }

  return msg;
}

bool PathSmoother::hasLineOfSight(
  const PathPoint & from,
  const PathPoint & to,
  const OccupancyGrid3D & grid,
  const ExplorerConfig & config)
{
  const double length = distance(from, to);
  const double step = std::max(0.05, grid.resolution() * 0.5);
  const int steps = std::max(1, static_cast<int>(std::ceil(length / step)));

  for (int i = 0; i <= steps; ++i) {
    const double t = static_cast<double>(i) / static_cast<double>(steps);
    const double x = from.x + (to.x - from.x) * t;
    const double y = from.y + (to.y - from.y) * t;
    const double z = from.z + (to.z - from.z) * t;
    if (!grid.isStateValid(x, y, z, config.safety_radius)) {
      return false;
    }
  }

  return true;
}

std::vector<PathPoint> PathSmoother::enforceMaxSpacing(
  const std::vector<PathPoint> & path,
  double max_spacing)
{
  if (path.size() < 2 || max_spacing <= 0.0) {
    return path;
  }

  std::vector<PathPoint> spaced;
  spaced.push_back(path.front());

  for (std::size_t i = 1; i < path.size(); ++i) {
    const PathPoint from = spaced.back();
    const PathPoint to = path[i];
    const double segment_length = distance(from, to);
    const int inserts = static_cast<int>(std::floor(segment_length / max_spacing));

    for (int j = 1; j <= inserts; ++j) {
      const double t = (j * max_spacing) / segment_length;
      if (t >= 1.0) {
        continue;
      }
      spaced.push_back(PathPoint{
        from.x + (to.x - from.x) * t,
        from.y + (to.y - from.y) * t,
        from.z + (to.z - from.z) * t});
    }
    spaced.push_back(to);
  }

  return spaced;
}

}  // namespace uav_frontier_exploration_3d_ros2
