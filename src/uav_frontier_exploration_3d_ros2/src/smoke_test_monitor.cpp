#include <chrono>

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <octomap_msgs/msg/octomap.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>
#include <visualization_msgs/msg/marker_array.hpp>

using namespace std::chrono_literals;

class SmokeTestMonitor : public rclcpp::Node
{
public:
  SmokeTestMonitor()
  : Node("smoke_test_monitor")
  {
    pass_label_ = declare_parameter<std::string>("pass_label", "SMOKE_TEST_PASS");

    odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
      "/odom", rclcpp::QoS(10),
      [this](const nav_msgs::msg::Odometry::SharedPtr) { got_odom_ = true; });
    map_sub_ = create_subscription<octomap_msgs::msg::Octomap>(
      "/octomap_binary", rclcpp::QoS(1).transient_local().reliable(),
      [this](const octomap_msgs::msg::Octomap::SharedPtr) { got_map_ = true; });
    status_sub_ = create_subscription<std_msgs::msg::String>(
      "/planner_status", rclcpp::QoS(10),
      [this](const std_msgs::msg::String::SharedPtr msg) {
        got_status_ = true;
        last_status_ = msg->data;
      });
    goal_sub_ = create_subscription<geometry_msgs::msg::PoseStamped>(
      "/exploration_goal", rclcpp::QoS(10),
      [this](const geometry_msgs::msg::PoseStamped::SharedPtr) { got_goal_ = true; });
    global_path_sub_ = create_subscription<nav_msgs::msg::Path>(
      "/global_path", rclcpp::QoS(10),
      [this](const nav_msgs::msg::Path::SharedPtr msg) {
        got_global_path_ = !msg->poses.empty();
        global_path_points_ = msg->poses.size();
      });
    smoothed_path_sub_ = create_subscription<nav_msgs::msg::Path>(
      "/smoothed_path", rclcpp::QoS(10),
      [this](const nav_msgs::msg::Path::SharedPtr msg) {
        got_smoothed_path_ = !msg->poses.empty();
        smoothed_path_points_ = msg->poses.size();
      });
    waypoint_sub_ = create_subscription<geometry_msgs::msg::PoseStamped>(
      "/way_point", rclcpp::QoS(10),
      [this](const geometry_msgs::msg::PoseStamped::SharedPtr) { got_waypoint_ = true; });
    frontier_marker_sub_ = create_subscription<visualization_msgs::msg::MarkerArray>(
      "/frontier_markers", rclcpp::QoS(10),
      [this](const visualization_msgs::msg::MarkerArray::SharedPtr) { got_frontier_markers_ = true; });
    debug_marker_sub_ = create_subscription<visualization_msgs::msg::MarkerArray>(
      "/planner_debug_markers", rclcpp::QoS(10),
      [this](const visualization_msgs::msg::MarkerArray::SharedPtr) { got_debug_markers_ = true; });

    timer_ = create_wall_timer(1s, std::bind(&SmokeTestMonitor::report, this));
  }

private:
  void report()
  {
    RCLCPP_INFO(
      get_logger(),
      "SMOKE odom=%d map=%d status=%d goal=%d global_path=%d(%zu) smoothed_path=%d(%zu) "
      "waypoint=%d frontier_markers=%d debug_markers=%d last_status='%s'",
      got_odom_, got_map_, got_status_, got_goal_, got_global_path_, global_path_points_,
      got_smoothed_path_, smoothed_path_points_, got_waypoint_, got_frontier_markers_,
      got_debug_markers_, last_status_.c_str());

    if (got_odom_ && got_map_ && got_status_ && got_goal_ && got_global_path_ &&
      got_smoothed_path_ && got_waypoint_ && got_frontier_markers_ && got_debug_markers_)
    {
      RCLCPP_INFO(get_logger(), "%s", pass_label_.c_str());
      rclcpp::shutdown();
    }
  }

  bool got_odom_{false};
  bool got_map_{false};
  bool got_status_{false};
  bool got_goal_{false};
  bool got_global_path_{false};
  bool got_smoothed_path_{false};
  bool got_waypoint_{false};
  bool got_frontier_markers_{false};
  bool got_debug_markers_{false};
  std::size_t global_path_points_{0};
  std::size_t smoothed_path_points_{0};
  std::string last_status_;
  std::string pass_label_;

  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<octomap_msgs::msg::Octomap>::SharedPtr map_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr status_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr goal_sub_;
  rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr global_path_sub_;
  rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr smoothed_path_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr waypoint_sub_;
  rclcpp::Subscription<visualization_msgs::msg::MarkerArray>::SharedPtr frontier_marker_sub_;
  rclcpp::Subscription<visualization_msgs::msg::MarkerArray>::SharedPtr debug_marker_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<SmokeTestMonitor>());
  rclcpp::shutdown();
  return 0;
}
