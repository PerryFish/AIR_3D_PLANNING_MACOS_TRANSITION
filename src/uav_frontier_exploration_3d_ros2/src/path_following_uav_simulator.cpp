#include <algorithm>
#include <chrono>
#include <cmath>
#include <deque>
#include <vector>

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>
#include <visualization_msgs/msg/marker.hpp>

using namespace std::chrono_literals;

namespace
{
geometry_msgs::msg::Quaternion yawToQuaternion(const double yaw)
{
  geometry_msgs::msg::Quaternion q;
  q.z = std::sin(yaw * 0.5);
  q.w = std::cos(yaw * 0.5);
  return q;
}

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

class PathFollowingUavSimulator : public rclcpp::Node
{
public:
  PathFollowingUavSimulator()
  : Node("path_following_uav_simulator")
  {
    sim_speed_mps_ = declare_parameter<double>("sim_speed_mps", 0.5);
    update_rate_hz_ = declare_parameter<double>("update_rate_hz", 20.0);
    max_trail_points_ = declare_parameter<int>("max_trail_points", 2000);
    ignore_single_point_paths_ = declare_parameter<bool>("ignore_single_point_paths", false);
    prefer_active_path_ = declare_parameter<bool>("prefer_active_path", false);
    active_path_keep_distance_m_ = declare_parameter<double>("active_path_keep_distance_m", 1.0);

    position_.x = 0.0;
    position_.y = 0.0;
    position_.z = 1.0;
    yaw_ = 0.0;

    odom_pub_ = create_publisher<nav_msgs::msg::Odometry>("/odom", rclcpp::QoS(10));
    pose_pub_ = create_publisher<geometry_msgs::msg::PoseStamped>("/simulated_uav_pose", rclcpp::QoS(10));
    marker_pub_ = create_publisher<visualization_msgs::msg::Marker>("/simulated_uav_marker", rclcpp::QoS(10));
    trail_pub_ = create_publisher<nav_msgs::msg::Path>("/uav_trail", rclcpp::QoS(10));
    status_pub_ = create_publisher<std_msgs::msg::String>("/path_follow_status", rclcpp::QoS(10));

    path_sub_ = create_subscription<nav_msgs::msg::Path>(
      "/smoothed_path", rclcpp::QoS(10),
      std::bind(&PathFollowingUavSimulator::onPath, this, std::placeholders::_1));
    waypoint_sub_ = create_subscription<geometry_msgs::msg::PoseStamped>(
      "/way_point", rclcpp::QoS(10),
      [this](const geometry_msgs::msg::PoseStamped::SharedPtr msg) {
        last_waypoint_ = *msg;
        got_waypoint_ = true;
      });

    const auto period = std::chrono::duration<double>(1.0 / std::max(update_rate_hz_, 1.0));
    timer_ = create_wall_timer(
      std::chrono::duration_cast<std::chrono::nanoseconds>(period),
      std::bind(&PathFollowingUavSimulator::update, this));

    RCLCPP_INFO(get_logger(), "Path following UAV simulator started");
  }

private:
  void onPath(const nav_msgs::msg::Path::SharedPtr msg)
  {
    if (msg->poses.empty()) {
      return;
    }
    if (ignore_single_point_paths_ && msg->poses.size() < 2) {
      status_ = "PATH_REJECTED_TOO_SHORT";
      publishPathStatus();
      RCLCPP_INFO_THROTTLE(
        get_logger(), *get_clock(), 2000,
        "PATH_REJECTED_TOO_SHORT single-point smoothed path in exploration-loop mode");
      return;
    }
    if (prefer_active_path_ && status_ == "FOLLOWING" && target_index_ < path_.size()) {
      const auto & active_goal = path_.back();
      const auto & new_goal = msg->poses.back().pose.position;
      const double active_goal_distance = distance3d(position_, active_goal);
      const double new_goal_distance = distance3d(position_, new_goal);
      if (active_goal_distance > active_path_keep_distance_m_) {
        status_ = "PATH_REJECTED_ACTIVE_PATH";
        publishPathStatus();
        RCLCPP_INFO_THROTTLE(
          get_logger(), *get_clock(), 2000,
          "PATH_REJECTED_ACTIVE_PATH active_goal_distance=%.2f new_goal_distance=%.2f",
          active_goal_distance, new_goal_distance);
        status_ = "FOLLOWING";
        return;
      }
    }

    path_.clear();
    path_.reserve(msg->poses.size());
    for (const auto & pose : msg->poses) {
      path_.push_back(pose.pose.position);
    }

    target_index_ = 0;
    skipReachedTargets();
    status_ = "FOLLOWING";
    RCLCPP_INFO(
      get_logger(), "Received smoothed path with %zu points, target_index=%zu",
      path_.size(), target_index_);
  }

  void skipReachedTargets()
  {
    while (target_index_ < path_.size() && distance3d(position_, path_[target_index_]) < 0.05) {
      ++target_index_;
    }
  }

  void update()
  {
    const double dt = 1.0 / std::max(update_rate_hz_, 1.0);
    moveAlongPath(dt);
    publishState();
  }

  void moveAlongPath(const double dt)
  {
    if (target_index_ >= path_.size()) {
      if (!path_.empty() && status_ == "FOLLOWING") {
        status_ = "PATH_FINISHED";
      } else if (path_.empty() && status_ == "IDLE") {
        status_ = "WAITING_FOR_NEW_PATH";
      }
      return;
    }

    auto & target = path_[target_index_];
    const double dx = target.x - position_.x;
    const double dy = target.y - position_.y;
    const double dz = target.z - position_.z;
    const double distance = std::sqrt(dx * dx + dy * dy + dz * dz);

    if (distance < 0.05) {
      ++target_index_;
      skipReachedTargets();
      return;
    }

    yaw_ = std::atan2(dy, dx);
    const double step = std::min(sim_speed_mps_ * dt, distance);
    position_.x += dx / distance * step;
    position_.y += dy / distance * step;
    position_.z += dz / distance * step;
  }

  void publishState()
  {
    const auto stamp = now();
    const auto orientation = yawToQuaternion(yaw_);

    nav_msgs::msg::Odometry odom;
    odom.header.stamp = stamp;
    odom.header.frame_id = "map";
    odom.child_frame_id = "base_link";
    odom.pose.pose.position = position_;
    odom.pose.pose.orientation = orientation;
    odom.twist.twist.linear.x = sim_speed_mps_;
    odom_pub_->publish(odom);

    geometry_msgs::msg::PoseStamped pose;
    pose.header = odom.header;
    pose.pose = odom.pose.pose;
    pose_pub_->publish(pose);

    visualization_msgs::msg::Marker marker;
    marker.header = odom.header;
    marker.ns = "simulated_uav";
    marker.id = 0;
    marker.type = visualization_msgs::msg::Marker::CUBE;
    marker.action = visualization_msgs::msg::Marker::ADD;
    marker.pose = odom.pose.pose;
    marker.scale.x = 0.4;
    marker.scale.y = 0.4;
    marker.scale.z = 0.15;
    marker.color.r = 0.05f;
    marker.color.g = 0.85f;
    marker.color.b = 0.25f;
    marker.color.a = 1.0f;
    marker_pub_->publish(marker);

    geometry_msgs::msg::PoseStamped trail_pose = pose;
    if (trail_.empty() || distance3d(trail_.back().pose.position, trail_pose.pose.position) > 0.02) {
      trail_.push_back(trail_pose);
      while (static_cast<int>(trail_.size()) > max_trail_points_) {
        trail_.pop_front();
      }
    }

    nav_msgs::msg::Path trail_msg;
    trail_msg.header.stamp = stamp;
    trail_msg.header.frame_id = "map";
    trail_msg.poses.assign(trail_.begin(), trail_.end());
    trail_pub_->publish(trail_msg);

    std_msgs::msg::String status_msg;
    status_msg.data = status_;
    status_pub_->publish(status_msg);
  }

  void publishPathStatus()
  {
    std_msgs::msg::String status_msg;
    status_msg.data = status_;
    status_pub_->publish(status_msg);
  }

  double sim_speed_mps_{0.5};
  double update_rate_hz_{20.0};
  int max_trail_points_{2000};
  bool ignore_single_point_paths_{false};
  bool prefer_active_path_{false};
  double active_path_keep_distance_m_{1.0};
  geometry_msgs::msg::Point position_;
  double yaw_{0.0};
  std::vector<geometry_msgs::msg::Point> path_;
  std::size_t target_index_{0};
  std::deque<geometry_msgs::msg::PoseStamped> trail_;
  geometry_msgs::msg::PoseStamped last_waypoint_;
  bool got_waypoint_{false};
  std::string status_{"IDLE"};

  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr pose_pub_;
  rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr marker_pub_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr trail_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_pub_;
  rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr path_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr waypoint_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<PathFollowingUavSimulator>());
  rclcpp::shutdown();
  return 0;
}
