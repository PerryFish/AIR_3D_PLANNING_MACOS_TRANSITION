#pragma once

#include <map>
#include <set>
#include <string>
#include <tuple>

#include <geometry_msgs/msg/point.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <octomap/OcTree.h>
#include <octomap_msgs/msg/octomap.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>
#include <visualization_msgs/msg/marker_array.hpp>

namespace uav_frontier_exploration_3d_ros2
{

class SimulatedExplorationMapper : public rclcpp::Node
{
public:
  SimulatedExplorationMapper();

private:
  using Key = std::tuple<int, int, int>;

  struct Cell
  {
    geometry_msgs::msg::Point center;
    bool occupied{false};
  };

  void buildGroundTruth();
  void revealAroundRobot();
  void publishMapAndMetrics();
  void publishMarkers(const rclcpp::Time & stamp);
  void onOdom(const nav_msgs::msg::Odometry::SharedPtr msg);
  bool isOccupied(const double x, const double y, const double z) const;
  bool isOccupiedSmall(const double x, const double y, const double z) const;
  bool isOccupiedLarge(const double x, const double y, const double z) const;
  bool insideBox(
    const double x, const double y, const double z,
    const double cx, const double cy, const double cz,
    const double sx, const double sy, const double sz) const;
  double distance(
    const geometry_msgs::msg::Point & a,
    const geometry_msgs::msg::Point & b) const;
  std::string metricsJson() const;

  double resolution_{0.3};
  double sensor_range_{3.0};
  double publish_rate_hz_{1.0};
  std::string map_variant_{"small"};
  double min_x_{-0.6};
  double max_x_{7.5};
  double min_y_{-1.8};
  double max_y_{1.8};
  double min_z_{0.6};
  double max_z_{1.8};

  bool got_odom_{false};
  geometry_msgs::msg::Point robot_position_;
  geometry_msgs::msg::Point last_robot_position_;
  double distance_traveled_{0.0};
  std::size_t update_count_{0};

  std::map<Key, Cell> ground_truth_;
  std::set<Key> observed_;

  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Publisher<octomap_msgs::msg::Octomap>::SharedPtr map_pub_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr observed_marker_pub_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr coverage_marker_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr metrics_pub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace uav_frontier_exploration_3d_ros2
