#include <chrono>
#include <cmath>
#include <string>

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <octomap_msgs/msg/octomap.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>

using namespace std::chrono_literals;

namespace
{
double distance3d(
  const geometry_msgs::msg::Point & a,
  const geometry_msgs::msg::Point & b)
{
  const double dx = b.x - a.x;
  const double dy = b.y - a.y;
  const double dz = b.z - a.z;
  return std::sqrt(dx * dx + dy * dy + dz * dz);
}
}  // namespace

class GazeboFollowPathMonitor : public rclcpp::Node
{
public:
  GazeboFollowPathMonitor()
  : Node("gazebo_follow_path_monitor")
  {
    odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
      "/odom", rclcpp::QoS(10),
      std::bind(&GazeboFollowPathMonitor::onOdom, this, std::placeholders::_1));
    map_sub_ = create_subscription<octomap_msgs::msg::Octomap>(
      "/octomap_binary", rclcpp::QoS(1).transient_local().reliable(),
      [this](const octomap_msgs::msg::Octomap::SharedPtr) { got_map_ = true; });
    status_sub_ = create_subscription<std_msgs::msg::String>(
      "/planner_status", rclcpp::QoS(10),
      [this](const std_msgs::msg::String::SharedPtr msg) {
        got_status_ = true;
        last_status_ = msg->data;
        if (msg->data.find("GOAL_PATH_FOUND") != std::string::npos) {
          got_goal_path_found_ = true;
        }
      });
    global_path_sub_ = create_subscription<nav_msgs::msg::Path>(
      "/global_path", rclcpp::QoS(10),
      [this](const nav_msgs::msg::Path::SharedPtr msg) {
        got_global_path_ = !msg->poses.empty();
      });
    smoothed_path_sub_ = create_subscription<nav_msgs::msg::Path>(
      "/smoothed_path", rclcpp::QoS(10),
      [this](const nav_msgs::msg::Path::SharedPtr msg) {
        got_smoothed_path_ = !msg->poses.empty();
      });
    waypoint_sub_ = create_subscription<geometry_msgs::msg::PoseStamped>(
      "/way_point", rclcpp::QoS(10),
      [this](const geometry_msgs::msg::PoseStamped::SharedPtr) { got_waypoint_ = true; });
    sim_pose_sub_ = create_subscription<geometry_msgs::msg::PoseStamped>(
      "/simulated_uav_pose", rclcpp::QoS(10),
      [this](const geometry_msgs::msg::PoseStamped::SharedPtr msg) {
        got_sim_pose_ = true;
        last_sim_pose_ = msg->pose.position;
        if (!got_initial_sim_pose_) {
          initial_sim_pose_ = last_sim_pose_;
          got_initial_sim_pose_ = true;
        }
        simulated_moved_distance_ = std::max(
          simulated_moved_distance_, distance3d(initial_sim_pose_, last_sim_pose_));
      });
    gazebo_model_pose_sub_ = create_subscription<geometry_msgs::msg::PoseStamped>(
      "/gazebo_model_pose", rclcpp::QoS(10),
      [this](const geometry_msgs::msg::PoseStamped::SharedPtr msg) {
        got_gazebo_model_pose_ = true;
        gazebo_model_pose_samples_++;
        last_gazebo_model_pose_ = msg->pose.position;
        if (!got_initial_gazebo_model_pose_) {
          initial_gazebo_model_pose_ = last_gazebo_model_pose_;
          got_initial_gazebo_model_pose_ = true;
        }
        gazebo_model_distance_ = std::max(
          gazebo_model_distance_, distance3d(initial_gazebo_model_pose_, last_gazebo_model_pose_));
        updateConsistencyErrors();
      });
    gazebo_model_path_sub_ = create_subscription<nav_msgs::msg::Path>(
      "/gazebo_model_path", rclcpp::QoS(10),
      [this](const nav_msgs::msg::Path::SharedPtr msg) {
        got_gazebo_model_path_ = !msg->poses.empty();
        gazebo_model_path_points_ = msg->poses.size();
      });
    trail_sub_ = create_subscription<nav_msgs::msg::Path>(
      "/uav_trail", rclcpp::QoS(10),
      std::bind(&GazeboFollowPathMonitor::onTrail, this, std::placeholders::_1));

    timer_ = create_wall_timer(1s, std::bind(&GazeboFollowPathMonitor::report, this));
  }

private:
  void onOdom(const nav_msgs::msg::Odometry::SharedPtr msg)
  {
    got_odom_ = true;
    const auto current = msg->pose.pose.position;
    last_odom_pose_ = current;
    if (!got_initial_position_) {
      initial_position_ = current;
      got_initial_position_ = true;
    }
    moved_distance_ = std::max(moved_distance_, distance3d(initial_position_, current));
    updateConsistencyErrors();
  }

  void onTrail(const nav_msgs::msg::Path::SharedPtr msg)
  {
    got_trail_ = !msg->poses.empty();
    trail_points_ = msg->poses.size();
    if (trail_points_ > last_trail_points_) {
      trail_grew_ = true;
      last_trail_points_ = trail_points_;
    }
  }

  void report()
  {
    RCLCPP_INFO(
      get_logger(),
      "FOLLOW_CHECK odom=%d map=%d status=%d goal_path=%d global_path=%d smoothed_path=%d "
      "waypoint=%d trail=%d trail_points=%zu trail_grew=%d simulated_moved=%.2f "
      "gazebo_model_pose=%d gazebo_model_path=%d gazebo_model_path_points=%zu gazebo_model_samples=%zu "
      "gazebo_model_distance=%.2f odom_model_error=%.3f sim_pose_model_error=%.3f "
      "last_status='%s'",
      got_odom_, got_map_, got_status_, got_goal_path_found_, got_global_path_,
      got_smoothed_path_, got_waypoint_, got_trail_, trail_points_, trail_grew_,
      simulated_moved_distance_, got_gazebo_model_pose_, got_gazebo_model_path_,
      gazebo_model_path_points_, gazebo_model_pose_samples_, gazebo_model_distance_,
      odom_model_position_error_, sim_pose_model_position_error_, last_status_.c_str());

    if (got_odom_ && got_map_ && got_goal_path_found_ && got_global_path_ &&
      got_smoothed_path_ && got_waypoint_ && trail_grew_ && trail_points_ >= 30 &&
      moved_distance_ >= 2.0 && simulated_moved_distance_ >= 2.0 &&
      got_gazebo_model_pose_ && got_gazebo_model_path_ &&
      gazebo_model_pose_samples_ >= 20 && gazebo_model_distance_ >= 2.0 &&
      odom_model_position_error_ <= 0.30 && sim_pose_model_position_error_ <= 0.30)
    {
      RCLCPP_INFO(get_logger(), "GAZEBO_FOLLOW_PATH_TEST_PASS");
      rclcpp::shutdown();
    } else if (got_goal_path_found_ && moved_distance_ >= 2.0 &&
      gazebo_model_pose_samples_ > 20 && gazebo_model_distance_ < 0.3)
    {
      RCLCPP_ERROR(
        get_logger(), "GAZEBO_MODEL_NOT_MOVING_FAIL simulated_moved=%.2f gazebo_model_distance=%.2f",
        moved_distance_, gazebo_model_distance_);
    }
  }

  void updateConsistencyErrors()
  {
    if (got_odom_ && got_gazebo_model_pose_) {
      odom_model_position_error_ = distance3d(last_odom_pose_, last_gazebo_model_pose_);
    }
    if (got_sim_pose_ && got_gazebo_model_pose_) {
      sim_pose_model_position_error_ = distance3d(last_sim_pose_, last_gazebo_model_pose_);
    }
  }

  bool got_odom_{false};
  bool got_map_{false};
  bool got_status_{false};
  bool got_goal_path_found_{false};
  bool got_global_path_{false};
  bool got_smoothed_path_{false};
  bool got_waypoint_{false};
  bool got_sim_pose_{false};
  bool got_trail_{false};
  bool trail_grew_{false};
  bool got_initial_position_{false};
  bool got_initial_sim_pose_{false};
  bool got_gazebo_model_pose_{false};
  bool got_gazebo_model_path_{false};
  bool got_initial_gazebo_model_pose_{false};
  std::size_t trail_points_{0};
  std::size_t last_trail_points_{0};
  std::size_t gazebo_model_pose_samples_{0};
  std::size_t gazebo_model_path_points_{0};
  double moved_distance_{0.0};
  double simulated_moved_distance_{0.0};
  double gazebo_model_distance_{0.0};
  double odom_model_position_error_{999.0};
  double sim_pose_model_position_error_{999.0};
  std::string last_status_;
  geometry_msgs::msg::Point initial_position_;
  geometry_msgs::msg::Point initial_sim_pose_;
  geometry_msgs::msg::Point initial_gazebo_model_pose_;
  geometry_msgs::msg::Point last_odom_pose_;
  geometry_msgs::msg::Point last_sim_pose_;
  geometry_msgs::msg::Point last_gazebo_model_pose_;

  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<octomap_msgs::msg::Octomap>::SharedPtr map_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr status_sub_;
  rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr global_path_sub_;
  rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr smoothed_path_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr waypoint_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr sim_pose_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr gazebo_model_pose_sub_;
  rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr gazebo_model_path_sub_;
  rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr trail_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<GazeboFollowPathMonitor>());
  rclcpp::shutdown();
  return 0;
}
