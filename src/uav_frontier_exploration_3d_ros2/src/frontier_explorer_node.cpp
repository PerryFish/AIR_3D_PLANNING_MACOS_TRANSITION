#include <algorithm>
#include <chrono>
#include <functional>
#include <memory>
#include <string>
#include <vector>

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <octomap/AbstractOcTree.h>
#include <octomap/OcTree.h>
#include <octomap_msgs/conversions.h>
#include <octomap_msgs/msg/octomap.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>
#include <visualization_msgs/msg/marker.hpp>
#include <visualization_msgs/msg/marker_array.hpp>

#include "uav_frontier_exploration_3d_ros2/frontier_explorer.hpp"
#include "uav_frontier_exploration_3d_ros2/global_planner_3d.hpp"
#include "uav_frontier_exploration_3d_ros2/occupancy_grid_3d.hpp"
#include "uav_frontier_exploration_3d_ros2/path_smoother.hpp"
#include "uav_frontier_exploration_3d_ros2/replan_manager.hpp"

namespace uav_frontier_exploration_3d_ros2
{

class FrontierExplorerNode : public rclcpp::Node
{
public:
  FrontierExplorerNode()
  : Node("frontier_explorer_node")
  {
    loadParameters();

    octomap_sub_ = create_subscription<octomap_msgs::msg::Octomap>(
      octomap_topic_, rclcpp::SensorDataQoS(),
      std::bind(&FrontierExplorerNode::octomapCallback, this, std::placeholders::_1));
    odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
      odom_topic_, rclcpp::SensorDataQoS(),
      std::bind(&FrontierExplorerNode::odomCallback, this, std::placeholders::_1));

    goal_pub_ = create_publisher<geometry_msgs::msg::PoseStamped>(exploration_goal_topic_, rclcpp::QoS(10));
    waypoint_pub_ = create_publisher<geometry_msgs::msg::PoseStamped>(waypoint_topic_, rclcpp::QoS(10));
    global_path_pub_ = create_publisher<nav_msgs::msg::Path>(global_path_topic_, rclcpp::QoS(10));
    smoothed_path_pub_ = create_publisher<nav_msgs::msg::Path>(smoothed_path_topic_, rclcpp::QoS(10));
    marker_pub_ = create_publisher<visualization_msgs::msg::MarkerArray>(frontier_marker_topic_, rclcpp::QoS(10));
    debug_marker_pub_ = create_publisher<visualization_msgs::msg::MarkerArray>(
      planner_debug_marker_topic_, rclcpp::QoS(10));
    status_pub_ = create_publisher<std_msgs::msg::String>(planner_status_topic_, rclcpp::QoS(10));

    const auto period = std::chrono::duration<double>(1.0 / std::max(0.1, config_.planning_rate_hz));
    timer_ = create_wall_timer(
      std::chrono::duration_cast<std::chrono::nanoseconds>(period),
      std::bind(&FrontierExplorerNode::planningTimerCallback, this));

    publishStatus("waiting_for_octomap_and_odom");
  }

private:
  void loadParameters()
  {
    config_.map_frame = declare_parameter<std::string>("map_frame", "map");
    config_.robot_frame = declare_parameter<std::string>("robot_frame", "base_link");
    octomap_topic_ = declare_parameter<std::string>("octomap_topic", "/octomap_binary");
    odom_topic_ = declare_parameter<std::string>("odom_topic", "/odom");
    exploration_goal_topic_ = declare_parameter<std::string>("exploration_goal_topic", "/exploration_goal");
    waypoint_topic_ = declare_parameter<std::string>("waypoint_topic", "/way_point");
    global_path_topic_ = declare_parameter<std::string>("global_path_topic", "/global_path");
    smoothed_path_topic_ = declare_parameter<std::string>("smoothed_path_topic", "/smoothed_path");
    frontier_marker_topic_ = declare_parameter<std::string>("frontier_marker_topic", "/frontier_markers");
    planner_debug_marker_topic_ = declare_parameter<std::string>(
      "planner_debug_marker_topic", "/planner_debug_markers");
    planner_status_topic_ = declare_parameter<std::string>("planner_status_topic", "/planner_status");

    config_.planning_rate_hz = declare_parameter<double>("planning_rate_hz", 1.0);
    config_.voxel_resolution = declare_parameter<double>("voxel_resolution", 0.2);
    config_.frontier_cluster_distance = declare_parameter<double>("frontier_cluster_distance", 1.0);
    config_.frontier_min_cluster_size = declare_parameter<int>("frontier_min_cluster_size", 5);
    config_.min_goal_distance = declare_parameter<double>("min_goal_distance", 1.0);
    config_.max_goal_distance = declare_parameter<double>("max_goal_distance", 25.0);
    config_.information_gain_weight = declare_parameter<double>("information_gain_weight", 1.0);
    config_.distance_weight = declare_parameter<double>("distance_weight", 0.4);
    config_.height_weight = declare_parameter<double>("height_weight", 0.2);
    config_.sensor_range = declare_parameter<double>("sensor_range", 10.0);
    config_.min_x = declare_parameter<double>("min_x", -50.0);
    config_.max_x = declare_parameter<double>("max_x", 50.0);
    config_.min_y = declare_parameter<double>("min_y", -50.0);
    config_.max_y = declare_parameter<double>("max_y", 50.0);
    config_.min_z = declare_parameter<double>("min_z", 0.3);
    config_.max_z = declare_parameter<double>("max_z", 5.0);
    config_.grid_resolution = declare_parameter<double>("grid_resolution", 0.3);
    config_.safety_radius = declare_parameter<double>("safety_radius", 0.4);
    config_.heuristic_weight = declare_parameter<double>("heuristic_weight", 1.2);
    config_.max_planning_time = declare_parameter<double>("max_planning_time", 1.0);
    config_.max_expanded_nodes = declare_parameter<int>("max_expanded_nodes", 200000);
    config_.goal_tolerance = declare_parameter<double>("goal_tolerance", 0.5);
    config_.allow_unknown_traversal = declare_parameter<bool>("allow_unknown_traversal", false);
    config_.astar_neighbor_mode = declare_parameter<int>("astar_neighbor_mode", 26);
    config_.enable_path_smoothing = declare_parameter<bool>("enable_path_smoothing", true);
    config_.max_waypoint_spacing = declare_parameter<double>("max_waypoint_spacing", 1.0);
    config_.max_replan_failures = declare_parameter<int>("max_replan_failures", 5);
    config_.failed_goal_blacklist_radius = declare_parameter<double>("failed_goal_blacklist_radius", 1.0);
    config_.failed_goal_blacklist_timeout = declare_parameter<double>("failed_goal_blacklist_timeout", 30.0);
    min_executable_path_length_ = declare_parameter<double>("min_executable_path_length", 0.8);
  }

  void octomapCallback(const octomap_msgs::msg::Octomap::SharedPtr msg)
  {
    std::unique_ptr<octomap::AbstractOcTree> abstract_tree(octomap_msgs::msgToMap(*msg));
    if (!abstract_tree) {
      publishStatus("octomap_conversion_failed");
      return;
    }

    auto * octree = dynamic_cast<octomap::OcTree *>(abstract_tree.get());
    if (octree == nullptr) {
      publishStatus("octomap_is_not_oc_tree");
      return;
    }

    octree_ = std::make_shared<octomap::OcTree>(*octree);
    last_map_stamp_ = msg->header.stamp;
  }

  void odomCallback(const nav_msgs::msg::Odometry::SharedPtr msg)
  {
    robot_state_.x = msg->pose.pose.position.x;
    robot_state_.y = msg->pose.pose.position.y;
    robot_state_.z = msg->pose.pose.position.z;
    robot_state_.valid = true;
  }

  void planningTimerCallback()
  {
    if (!octree_) {
      publishStatus("waiting_for_octomap");
      return;
    }
    if (!robot_state_.valid) {
      publishStatus("waiting_for_odom");
      return;
    }

    const auto result = explorer_.plan(*octree_, robot_state_, config_);
    publishMarkers(result);

    if (!result.best_cluster.has_value()) {
      publishStatus("no_valid_frontier_goal");
      publishDebugMarkers({}, {});
      return;
    }

    OccupancyGrid3D grid(*octree_, config_);
    const PathPoint start{robot_state_.x, robot_state_.y, robot_state_.z};

    for (const auto & cluster : result.clusters) {
      const FrontierPoint goal_point = cluster.centroid;
      if (replan_manager_.isGoalBlacklisted(goal_point, config_)) {
        continue;
      }

      const PlanningResult path_result = global_planner_.plan(
        grid, start, PathPoint{goal_point.x, goal_point.y, goal_point.z}, config_);
      if (!path_result.success) {
        replan_manager_.markGoalFailed(goal_point, config_);
        publishStatus("PATH_FAILED " + path_result.failure_reason);
        continue;
      }

      const auto smoothed_path = path_smoother_.smooth(path_result.path, grid, config_);
      const double executable_length = pathLength(smoothed_path);
      if (path_result.path.size() < 2 || smoothed_path.size() < 2 ||
        executable_length < min_executable_path_length_)
      {
        replan_manager_.markGoalFailed(goal_point, config_);
        publishDebugMarkers(smoothed_path, replan_manager_.failedGoals(config_));
        publishStatus(
          "PATH_TOO_SHORT path_points=" + std::to_string(path_result.path.size()) +
          " smoothed_points=" + std::to_string(smoothed_path.size()) +
          " path_length=" + std::to_string(executable_length));
        continue;
      }
      publishGoal(goal_point);
      publishPaths(path_result.path, smoothed_path);
      publishWaypoint(smoothed_path);
      publishDebugMarkers(smoothed_path, replan_manager_.failedGoals(config_));
      replan_manager_.resetConsecutiveFailures();
      publishStatus(
        "GOAL_PATH_FOUND frontiers=" + std::to_string(result.frontiers.size()) +
        " clusters=" + std::to_string(result.clusters.size()) +
        " path_points=" + std::to_string(path_result.path.size()) +
        " expanded_nodes=" + std::to_string(path_result.expanded_nodes));
      return;
    }

    publishDebugMarkers({}, replan_manager_.failedGoals(config_));
    if (replan_manager_.noReachableFrontier(config_)) {
      publishStatus("NO_REACHABLE_FRONTIER");
    } else {
      publishStatus("NO_REACHABLE_FRONTIER_CANDIDATE");
    }
  }

  void publishGoal(const FrontierPoint & point)
  {
    geometry_msgs::msg::PoseStamped goal;
    goal.header.frame_id = config_.map_frame;
    goal.header.stamp = now();
    goal.pose.position.x = point.x;
    goal.pose.position.y = point.y;
    goal.pose.position.z = point.z;
    goal.pose.orientation.w = 1.0;

    goal_pub_->publish(goal);
  }

  void publishWaypoint(const std::vector<PathPoint> & path)
  {
    if (path.empty()) {
      return;
    }

    const PathPoint waypoint_point = path.size() > 1 ? path[1] : path.front();
    geometry_msgs::msg::PoseStamped waypoint;
    waypoint.header.frame_id = config_.map_frame;
    waypoint.header.stamp = now();
    waypoint.pose.position.x = waypoint_point.x;
    waypoint.pose.position.y = waypoint_point.y;
    waypoint.pose.position.z = waypoint_point.z;
    waypoint.pose.orientation.w = 1.0;
    waypoint_pub_->publish(waypoint);
  }

  void publishPaths(
    const std::vector<PathPoint> & global_path,
    const std::vector<PathPoint> & smoothed_path)
  {
    const auto stamp = now();
    global_path_pub_->publish(path_smoother_.toMessage(global_path, config_.map_frame, stamp));
    smoothed_path_pub_->publish(path_smoother_.toMessage(smoothed_path, config_.map_frame, stamp));
  }

  double pathLength(const std::vector<PathPoint> & path) const
  {
    double length = 0.0;
    for (std::size_t i = 1; i < path.size(); ++i) {
      const double dx = path[i].x - path[i - 1].x;
      const double dy = path[i].y - path[i - 1].y;
      const double dz = path[i].z - path[i - 1].z;
      length += std::sqrt(dx * dx + dy * dy + dz * dz);
    }
    return length;
  }

  void publishMarkers(const ExplorerResult & result)
  {
    visualization_msgs::msg::MarkerArray markers;
    markers.markers.push_back(makePointMarker(
      0, "frontier_points", result.frontiers, 0.15, 1.0, 0.2, 0.0, 0.7));

    std::vector<FrontierPoint> centroids;
    centroids.reserve(result.clusters.size());
    for (const auto & cluster : result.clusters) {
      centroids.push_back(cluster.centroid);
    }
    markers.markers.push_back(makePointMarker(
      1, "frontier_cluster_centroids", centroids, 0.35, 1.0, 0.8, 0.0, 0.9));

    if (result.best_cluster.has_value()) {
      markers.markers.push_back(makePointMarker(
        2, "best_frontier", {result.best_cluster->centroid}, 0.6, 0.2, 0.8, 1.0, 1.0));
    }

    marker_pub_->publish(markers);
  }

  void publishDebugMarkers(
    const std::vector<PathPoint> & path,
    const std::vector<FrontierPoint> & failed_goals)
  {
    visualization_msgs::msg::MarkerArray markers;

    std::vector<FrontierPoint> path_points;
    path_points.reserve(path.size());
    for (const auto & point : path) {
      path_points.push_back(FrontierPoint{point.x, point.y, point.z, 0.0});
    }
    markers.markers.push_back(makePointMarker(
      10, "global_path_points", path_points, 0.18, 0.0, 0.6, 1.0, 0.8));
    markers.markers.push_back(makePointMarker(
      11, "failed_frontier_goals", failed_goals, 0.45, 1.0, 0.0, 0.0, 0.9));

    debug_marker_pub_->publish(markers);
  }

  visualization_msgs::msg::Marker makePointMarker(
    int id,
    const std::string & ns,
    const std::vector<FrontierPoint> & points,
    double scale,
    double red,
    double green,
    double blue,
    double alpha) const
  {
    visualization_msgs::msg::Marker marker;
    marker.header.frame_id = config_.map_frame;
    marker.header.stamp = now();
    marker.ns = ns;
    marker.id = id;
    marker.type = visualization_msgs::msg::Marker::SPHERE_LIST;
    marker.action = points.empty() ? visualization_msgs::msg::Marker::DELETE : visualization_msgs::msg::Marker::ADD;
    marker.scale.x = scale;
    marker.scale.y = scale;
    marker.scale.z = scale;
    marker.color.r = red;
    marker.color.g = green;
    marker.color.b = blue;
    marker.color.a = alpha;

    for (const auto & point : points) {
      geometry_msgs::msg::Point marker_point;
      marker_point.x = point.x;
      marker_point.y = point.y;
      marker_point.z = point.z;
      marker.points.push_back(marker_point);
    }

    return marker;
  }

  void publishStatus(const std::string & status)
  {
    std_msgs::msg::String msg;
    msg.data = status;
    status_pub_->publish(msg);
  }

  ExplorerConfig config_;
  FrontierExplorer explorer_;
  RobotState robot_state_{0.0, 0.0, 0.0, false};
  std::shared_ptr<octomap::OcTree> octree_;
  rclcpp::Time last_map_stamp_;
  GlobalPlanner3D global_planner_;
  PathSmoother path_smoother_;
  ReplanManager replan_manager_;

  std::string octomap_topic_;
  std::string odom_topic_;
  std::string exploration_goal_topic_;
  std::string waypoint_topic_;
  std::string global_path_topic_;
  std::string smoothed_path_topic_;
  std::string frontier_marker_topic_;
  std::string planner_debug_marker_topic_;
  std::string planner_status_topic_;
  double min_executable_path_length_{0.8};

  rclcpp::Subscription<octomap_msgs::msg::Octomap>::SharedPtr octomap_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr goal_pub_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr waypoint_pub_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr global_path_pub_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr smoothed_path_pub_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr marker_pub_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr debug_marker_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_pub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace uav_frontier_exploration_3d_ros2

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<uav_frontier_exploration_3d_ros2::FrontierExplorerNode>());
  rclcpp::shutdown();
  return 0;
}
