#include "uav_frontier_exploration_3d_ros2/simulated_exploration_mapper.hpp"

#include <algorithm>
#include <cmath>
#include <sstream>
#include <vector>

#include <octomap_msgs/conversions.h>

namespace uav_frontier_exploration_3d_ros2
{

SimulatedExplorationMapper::SimulatedExplorationMapper()
: Node("simulated_exploration_mapper")
{
  resolution_ = declare_parameter<double>("resolution", 0.3);
  sensor_range_ = declare_parameter<double>("sensor_range", 3.0);
  publish_rate_hz_ = declare_parameter<double>("publish_rate_hz", 1.0);
  map_variant_ = declare_parameter<std::string>("map_variant", "small");
  const bool large = map_variant_ == "large";
  min_x_ = declare_parameter<double>("min_x", large ? -1.0 : -0.6);
  max_x_ = declare_parameter<double>("max_x", large ? 31.0 : 7.5);
  min_y_ = declare_parameter<double>("min_y", large ? -10.0 : -1.8);
  max_y_ = declare_parameter<double>("max_y", large ? 10.0 : 1.8);
  min_z_ = declare_parameter<double>("min_z", 0.6);
  max_z_ = declare_parameter<double>("max_z", large ? 2.0 : 1.8);

  buildGroundTruth();

  odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
    "/odom", rclcpp::QoS(20),
    std::bind(&SimulatedExplorationMapper::onOdom, this, std::placeholders::_1));
  map_pub_ = create_publisher<octomap_msgs::msg::Octomap>(
    "/octomap_binary", rclcpp::QoS(1).transient_local().reliable());
  observed_marker_pub_ = create_publisher<visualization_msgs::msg::MarkerArray>(
    "/observed_map_markers", rclcpp::QoS(1));
  coverage_marker_pub_ = create_publisher<visualization_msgs::msg::MarkerArray>(
    "/exploration_coverage_markers", rclcpp::QoS(1));
  metrics_pub_ = create_publisher<std_msgs::msg::String>("/exploration_metrics", rclcpp::QoS(10));

  const auto period = std::chrono::duration<double>(1.0 / std::max(0.1, publish_rate_hz_));
  timer_ = create_wall_timer(
    std::chrono::duration_cast<std::chrono::nanoseconds>(period),
    std::bind(&SimulatedExplorationMapper::publishMapAndMetrics, this));

  RCLCPP_INFO(
    get_logger(), "Simulated exploration mapper started variant=%s cells=%zu sensor_range=%.2f",
    map_variant_.c_str(), ground_truth_.size(), sensor_range_);
}

void SimulatedExplorationMapper::buildGroundTruth()
{
  ground_truth_.clear();
  int ix = 0;
  for (double x = min_x_; x <= max_x_ + 1e-6; x += resolution_, ++ix) {
    int iy = 0;
    for (double y = min_y_; y <= max_y_ + 1e-6; y += resolution_, ++iy) {
      int iz = 0;
      for (double z = min_z_; z <= max_z_ + 1e-6; z += resolution_, ++iz) {
        Cell cell;
        cell.center.x = x;
        cell.center.y = y;
        cell.center.z = z;
        cell.occupied = isOccupied(x, y, z);
        ground_truth_[Key{ix, iy, iz}] = cell;
      }
    }
  }
}

bool SimulatedExplorationMapper::insideBox(
  const double x, const double y, const double z,
  const double cx, const double cy, const double cz,
  const double sx, const double sy, const double sz) const
{
  return std::abs(x - cx) <= sx * 0.5 &&
         std::abs(y - cy) <= sy * 0.5 &&
         std::abs(z - cz) <= sz * 0.5;
}

bool SimulatedExplorationMapper::isOccupied(const double x, const double y, const double z) const
{
  if (map_variant_ == "large") {
    return isOccupiedLarge(x, y, z);
  }
  return isOccupiedSmall(x, y, z);
}

bool SimulatedExplorationMapper::isOccupiedSmall(const double x, const double y, const double z) const
{
  if (insideBox(x, y, z, 3.5, 1.8, 0.75, 8.0, 0.25, 1.5)) {
    return true;
  }
  if (insideBox(x, y, z, 3.5, -1.8, 0.75, 8.0, 0.25, 1.5)) {
    return true;
  }
  if (insideBox(x, y, z, 2.2, 0.85, 0.75, 0.6, 0.9, 1.5)) {
    return true;
  }
  if (insideBox(x, y, z, 3.8, -0.85, 0.75, 0.6, 0.9, 1.5)) {
    return true;
  }
  if (insideBox(x, y, z, 5.4, 0.65, 0.75, 0.6, 0.8, 1.5)) {
    return true;
  }
  return false;
}

bool SimulatedExplorationMapper::isOccupiedLarge(const double x, const double y, const double z) const
{
  if (insideBox(x, y, z, 15.0, 10.0, 0.9, 32.0, 0.35, 1.8) ||
    insideBox(x, y, z, 15.0, -10.0, 0.9, 32.0, 0.35, 1.8) ||
    insideBox(x, y, z, -1.0, 0.0, 0.9, 0.35, 20.0, 1.8) ||
    insideBox(x, y, z, 31.0, 0.0, 0.9, 0.35, 20.0, 1.8))
  {
    return true;
  }

  struct Box {double cx; double cy; double sx; double sy;};
  const std::vector<Box> walls = {
    {4.0, 5.8, 7.0, 0.35}, {4.0, -5.8, 7.0, 0.35},
    {7.5, 1.8, 0.35, 7.0}, {7.5, -6.8, 0.35, 4.2},
    {11.0, 7.2, 6.5, 0.35}, {11.0, -2.8, 6.5, 0.35},
    {14.0, 2.2, 0.35, 7.0}, {14.0, -7.2, 0.35, 4.0},
    {18.0, 5.5, 7.0, 0.35}, {18.0, -5.5, 7.0, 0.35},
    {21.5, 0.0, 0.35, 6.0}, {24.0, 7.0, 6.0, 0.35},
    {24.0, -2.0, 6.0, 0.35}, {27.0, 2.8, 0.35, 7.5}
  };
  for (const auto & wall : walls) {
    if (insideBox(x, y, z, wall.cx, wall.cy, 0.9, wall.sx, wall.sy, 1.8)) {
      return true;
    }
  }

  const std::vector<Box> pillars = {
    {3.2, 0.8, 0.8, 0.9}, {5.8, -1.2, 0.8, 1.1}, {9.8, 4.0, 1.0, 1.2},
    {12.4, -6.0, 1.0, 1.2}, {16.8, 0.6, 1.1, 1.1}, {19.6, -7.8, 1.0, 1.0},
    {23.0, 3.8, 1.2, 1.2}, {26.5, -5.8, 1.0, 1.4}, {29.0, 0.0, 1.0, 1.0}
  };
  for (const auto & pillar : pillars) {
    if (insideBox(x, y, z, pillar.cx, pillar.cy, 0.9, pillar.sx, pillar.sy, 1.8)) {
      return true;
    }
  }
  return false;
}

void SimulatedExplorationMapper::onOdom(const nav_msgs::msg::Odometry::SharedPtr msg)
{
  robot_position_ = msg->pose.pose.position;
  if (got_odom_) {
    distance_traveled_ += distance(last_robot_position_, robot_position_);
  }
  last_robot_position_ = robot_position_;
  got_odom_ = true;
}

void SimulatedExplorationMapper::revealAroundRobot()
{
  if (!got_odom_) {
    return;
  }

  for (const auto & [key, cell] : ground_truth_) {
    if (distance(robot_position_, cell.center) <= sensor_range_) {
      observed_.insert(key);
    }
  }
}

void SimulatedExplorationMapper::publishMapAndMetrics()
{
  revealAroundRobot();
  ++update_count_;

  octomap::OcTree tree(resolution_);
  for (const auto & key : observed_) {
    const auto it = ground_truth_.find(key);
    if (it == ground_truth_.end()) {
      continue;
    }
    const auto & cell = it->second;
    tree.updateNode(octomap::point3d(cell.center.x, cell.center.y, cell.center.z), cell.occupied);
  }
  tree.updateInnerOccupancy();

  octomap_msgs::msg::Octomap msg;
  if (octomap_msgs::binaryMapToMsg(tree, msg)) {
    msg.header.stamp = now();
    msg.header.frame_id = "map";
    map_pub_->publish(msg);
  }

  const auto stamp = now();
  publishMarkers(stamp);
  std_msgs::msg::String metrics;
  metrics.data = metricsJson();
  metrics_pub_->publish(metrics);
  RCLCPP_INFO_THROTTLE(
    get_logger(), *get_clock(), 2000, "EXPLORATION_MAP_UPDATE %s", metrics.data.c_str());
}

void SimulatedExplorationMapper::publishMarkers(const rclcpp::Time & stamp)
{
  visualization_msgs::msg::MarkerArray observed_markers;
  visualization_msgs::msg::Marker free_marker;
  free_marker.header.frame_id = "map";
  free_marker.header.stamp = stamp;
  free_marker.ns = "observed_free";
  free_marker.id = 0;
  free_marker.type = visualization_msgs::msg::Marker::CUBE_LIST;
  free_marker.action = visualization_msgs::msg::Marker::ADD;
  free_marker.scale.x = resolution_;
  free_marker.scale.y = resolution_;
  free_marker.scale.z = resolution_;
  free_marker.color.r = 0.15f;
  free_marker.color.g = 0.55f;
  free_marker.color.b = 1.0f;
  free_marker.color.a = map_variant_ == "large" ? 0.28f : 0.18f;

  visualization_msgs::msg::Marker occupied_marker = free_marker;
  occupied_marker.ns = "observed_occupied";
  occupied_marker.id = 1;
  occupied_marker.color.r = 0.9f;
  occupied_marker.color.g = 0.15f;
  occupied_marker.color.b = 0.08f;
  occupied_marker.color.a = 0.85f;

  for (const auto & key : observed_) {
    const auto it = ground_truth_.find(key);
    if (it == ground_truth_.end()) {
      continue;
    }
    if (it->second.occupied) {
      occupied_marker.points.push_back(it->second.center);
    } else {
      free_marker.points.push_back(it->second.center);
    }
  }

  observed_markers.markers.push_back(free_marker);
  observed_markers.markers.push_back(occupied_marker);
  observed_marker_pub_->publish(observed_markers);

  visualization_msgs::msg::MarkerArray coverage_markers;
  visualization_msgs::msg::Marker sensor_marker;
  sensor_marker.header.frame_id = "map";
  sensor_marker.header.stamp = stamp;
  sensor_marker.ns = "sensor_range";
  sensor_marker.id = 0;
  sensor_marker.type = visualization_msgs::msg::Marker::SPHERE;
  sensor_marker.action = visualization_msgs::msg::Marker::ADD;
  sensor_marker.pose.position = robot_position_;
  sensor_marker.pose.orientation.w = 1.0;
  sensor_marker.scale.x = sensor_range_ * 2.0;
  sensor_marker.scale.y = sensor_range_ * 2.0;
  sensor_marker.scale.z = sensor_range_ * 2.0;
  sensor_marker.color.r = 0.05f;
  sensor_marker.color.g = 0.9f;
  sensor_marker.color.b = 0.25f;
  sensor_marker.color.a = 0.08f;
  coverage_markers.markers.push_back(sensor_marker);
  coverage_marker_pub_->publish(coverage_markers);
}

double SimulatedExplorationMapper::distance(
  const geometry_msgs::msg::Point & a,
  const geometry_msgs::msg::Point & b) const
{
  const double dx = b.x - a.x;
  const double dy = b.y - a.y;
  const double dz = b.z - a.z;
  return std::sqrt(dx * dx + dy * dy + dz * dz);
}

std::string SimulatedExplorationMapper::metricsJson() const
{
  std::size_t occupied = 0;
  for (const auto & key : observed_) {
    const auto it = ground_truth_.find(key);
    if (it != ground_truth_.end() && it->second.occupied) {
      ++occupied;
    }
  }
  const std::size_t observed = observed_.size();
  const std::size_t total = ground_truth_.size();
  const std::size_t free = observed >= occupied ? observed - occupied : 0;
  const std::size_t unknown = total >= observed ? total - observed : 0;
  const double coverage = total > 0 ? static_cast<double>(observed) / static_cast<double>(total) : 0.0;

  std::ostringstream ss;
  ss.setf(std::ios::fixed);
  ss.precision(3);
  ss << "{"
     << "\"coverage\":" << coverage << ","
     << "\"observed_voxels\":" << observed << ","
     << "\"free_voxels\":" << free << ","
     << "\"occupied_voxels\":" << occupied << ","
     << "\"unknown_voxels\":" << unknown << ","
     << "\"cycle_count\":" << update_count_ << ","
     << "\"distance_traveled\":" << distance_traveled_
     << "}";
  return ss.str();
}

}  // namespace uav_frontier_exploration_3d_ros2

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<uav_frontier_exploration_3d_ros2::SimulatedExplorationMapper>());
  rclcpp::shutdown();
  return 0;
}
