#include <chrono>
#include <cmath>
#include <sstream>
#include <string>
#include <vector>

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>

using namespace std::chrono_literals;

namespace
{
double distance3d(const geometry_msgs::msg::Point & a, const geometry_msgs::msg::Point & b)
{
  const double dx = b.x - a.x;
  const double dy = b.y - a.y;
  const double dz = b.z - a.z;
  return std::sqrt(dx * dx + dy * dy + dz * dz);
}

double extractNumber(const std::string & json, const std::string & key, const double fallback = 0.0)
{
  const std::string token = "\"" + key + "\":";
  const auto pos = json.find(token);
  if (pos == std::string::npos) {
    return fallback;
  }
  const auto start = pos + token.size();
  const auto end = json.find_first_of(",}", start);
  try {
    return std::stod(json.substr(start, end - start));
  } catch (...) {
    return fallback;
  }
}
}  // namespace

class ExplorationManagerNode : public rclcpp::Node
{
public:
  ExplorationManagerNode()
  : Node("exploration_manager_node")
  {
    coverage_target_ = declare_parameter<double>("coverage_target", 0.60);
    goal_reached_radius_ = declare_parameter<double>("goal_reached_radius", 0.5);
    max_cycles_ = declare_parameter<int>("max_cycles", 10);
    max_runtime_sec_ = declare_parameter<double>("max_runtime_sec", 120.0);
    exploration_variant_ = declare_parameter<std::string>("exploration_variant", "small");
    min_goals_before_complete_ = declare_parameter<int>("min_goals_before_complete", 3);
    min_fallback_goals_before_complete_ =
      declare_parameter<int>("min_fallback_goals_before_complete", 3);
    max_short_path_replans_ = declare_parameter<int>("max_short_path_replans", 3);
    coverage_stall_timeout_sec_ = declare_parameter<double>("coverage_stall_timeout_sec", 5.0);
    coverage_min_delta_ = declare_parameter<double>("coverage_min_delta", 0.02);
    motion_stall_timeout_sec_ = declare_parameter<double>("motion_stall_timeout_sec", 5.0);
    motion_min_delta_ = declare_parameter<double>("motion_min_delta", 0.2);
    fallback_goal_min_distance_ = declare_parameter<double>("fallback_goal_min_distance", 1.2);

    odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
      "/odom", rclcpp::QoS(20),
      [this](const nav_msgs::msg::Odometry::SharedPtr msg) {
        odom_position_ = msg->pose.pose.position;
        got_odom_ = true;
      });
    goal_sub_ = create_subscription<geometry_msgs::msg::PoseStamped>(
      "/exploration_goal", rclcpp::QoS(10),
      std::bind(&ExplorationManagerNode::onGoal, this, std::placeholders::_1));
    status_sub_ = create_subscription<std_msgs::msg::String>(
      "/planner_status", rclcpp::QoS(10),
      [this](const std_msgs::msg::String::SharedPtr msg) {
        last_planner_status_ = msg->data;
        if (msg->data.find("GOAL_PATH_FOUND") != std::string::npos) {
          ++replan_count_;
          if (msg->data.find("path_points=1 ") == std::string::npos) {
            consecutive_short_path_replans_ = 0;
          }
        }
        if (msg->data.find("PATH_TOO_SHORT") != std::string::npos ||
          msg->data.find("path_points=1 ") != std::string::npos)
        {
          ++short_path_reject_count_;
          ++consecutive_short_path_replans_;
        }
        if (msg->data.find("NO_REACHABLE_FRONTIER") != std::string::npos ||
          msg->data.find("no_valid_frontier_goal") != std::string::npos)
        {
          ++no_frontier_count_;
        }
      });
    path_status_sub_ = create_subscription<std_msgs::msg::String>(
      "/path_follow_status", rclcpp::QoS(10),
      [this](const std_msgs::msg::String::SharedPtr msg) {
        last_path_status_ = msg->data;
        if (msg->data == "PATH_REJECTED_TOO_SHORT") {
          ++short_path_reject_count_;
          ++consecutive_short_path_replans_;
        }
      });
    trail_sub_ = create_subscription<nav_msgs::msg::Path>(
      "/uav_trail", rclcpp::QoS(10),
      [this](const nav_msgs::msg::Path::SharedPtr msg) {
        trail_points_ = msg->poses.size();
        trail_length_ = pathLength(*msg);
        if (last_motion_progress_time_.nanoseconds() == 0 ||
          trail_length_ - last_motion_progress_length_ >= motion_min_delta_)
        {
          last_motion_progress_length_ = trail_length_;
          last_motion_progress_time_ = now();
        }
      });
    metrics_sub_ = create_subscription<std_msgs::msg::String>(
      "/exploration_metrics", rclcpp::QoS(10),
      [this](const std_msgs::msg::String::SharedPtr msg) {
        last_metrics_ = msg->data;
        coverage_ = extractNumber(msg->data, "coverage", coverage_);
        unknown_voxels_ = extractNumber(msg->data, "unknown_voxels", unknown_voxels_);
        if (last_coverage_progress_time_.nanoseconds() == 0 ||
          coverage_ - last_coverage_progress_value_ >= coverage_min_delta_)
        {
          last_coverage_progress_value_ = coverage_;
          last_coverage_progress_time_ = now();
        }
      });

    state_pub_ = create_publisher<std_msgs::msg::String>("/exploration_state", rclcpp::QoS(10));
    summary_pub_ = create_publisher<std_msgs::msg::String>("/exploration_summary", rclcpp::QoS(10));
    goal_pub_ = create_publisher<geometry_msgs::msg::PoseStamped>("/exploration_goal", rclcpp::QoS(10));
    waypoint_pub_ = create_publisher<geometry_msgs::msg::PoseStamped>("/way_point", rclcpp::QoS(10));
    global_path_pub_ = create_publisher<nav_msgs::msg::Path>("/global_path", rclcpp::QoS(10));
    smoothed_path_pub_ = create_publisher<nav_msgs::msg::Path>("/smoothed_path", rclcpp::QoS(10));

    if (exploration_variant_ == "large") {
      fallback_goals_.push_back(makePoint(3.0, 0.0, 1.2));
      fallback_goals_.push_back(makePoint(6.0, 0.0, 1.2));
      fallback_goals_.push_back(makePoint(9.0, 0.0, 1.2));
      fallback_goals_.push_back(makePoint(12.0, 0.0, 1.2));
      fallback_goals_.push_back(makePoint(15.0, 0.0, 1.2));
      fallback_goals_.push_back(makePoint(18.0, 0.0, 1.2));
      fallback_goals_.push_back(makePoint(21.0, 0.0, 1.2));
      fallback_goals_.push_back(makePoint(24.0, 0.0, 1.2));
      fallback_goals_.push_back(makePoint(27.0, 0.0, 1.2));
      fallback_goals_.push_back(makePoint(29.0, 0.0, 1.2));
      fallback_goals_.push_back(makePoint(29.0, 6.5, 1.2));
      fallback_goals_.push_back(makePoint(25.0, 6.5, 1.2));
      fallback_goals_.push_back(makePoint(21.0, 6.5, 1.2));
      fallback_goals_.push_back(makePoint(17.0, 6.5, 1.2));
      fallback_goals_.push_back(makePoint(13.0, 6.5, 1.2));
      fallback_goals_.push_back(makePoint(9.0, 6.5, 1.2));
      fallback_goals_.push_back(makePoint(5.0, 6.5, 1.2));
      fallback_goals_.push_back(makePoint(3.0, -6.5, 1.2));
      fallback_goals_.push_back(makePoint(7.0, -6.5, 1.2));
      fallback_goals_.push_back(makePoint(11.0, -6.5, 1.2));
      fallback_goals_.push_back(makePoint(15.0, -6.5, 1.2));
      fallback_goals_.push_back(makePoint(19.0, -6.5, 1.2));
      fallback_goals_.push_back(makePoint(23.0, -6.5, 1.2));
      fallback_goals_.push_back(makePoint(27.0, -6.5, 1.2));
      fallback_goals_.push_back(makePoint(29.0, -3.0, 1.2));
    } else {
      fallback_goals_.push_back(makePoint(2.6, 0.0, 1.2));
      fallback_goals_.push_back(makePoint(4.5, -0.6, 1.2));
      fallback_goals_.push_back(makePoint(6.4, 0.4, 1.2));
      fallback_goals_.push_back(makePoint(7.2, 0.0, 1.2));
    }

    start_time_ = now();
    last_coverage_progress_time_ = start_time_;
    last_motion_progress_time_ = start_time_;
    timer_ = create_wall_timer(1s, std::bind(&ExplorationManagerNode::update, this));
  }

private:
  void onGoal(const geometry_msgs::msg::PoseStamped::SharedPtr msg)
  {
    const auto p = msg->pose.position;
    if (!got_goal_ || distance3d(p, goal_position_) > 0.8) {
      ++goal_count_;
      goal_history_.push_back(p);
    }
    goal_position_ = p;
    got_goal_ = true;
  }

  void update()
  {
    std::string state = "PLANNING";
    if (!got_odom_) {
      state = "WAITING_FOR_ODOM";
    } else if (last_metrics_.empty()) {
      state = "WAITING_FOR_MAP";
    } else if (completionCriteriaMet()) {
      state = "EXPLORATION_COMPLETE";
    } else if (no_frontier_count_ >= 3 && fallback_goal_index_ >= fallback_goals_.size()) {
      state = "NO_REACHABLE_FRONTIER";
    } else if (got_goal_ && distance3d(odom_position_, goal_position_) <= goal_reached_radius_) {
      state = "GOAL_REACHED";
    } else if (last_path_status_ == "FOLLOWING") {
      state = "FOLLOWING_PATH";
    } else {
      state = "REPLAN";
    }

    const bool coverage_stalled =
      !last_metrics_.empty() &&
      (now() - last_coverage_progress_time_).seconds() >= coverage_stall_timeout_sec_;
    const bool motion_stalled =
      trail_points_ > 0 &&
      (now() - last_motion_progress_time_).seconds() >= motion_stall_timeout_sec_;
    const bool short_path_loop =
      consecutive_short_path_replans_ >= static_cast<std::size_t>(max_short_path_replans_);
    const bool goal_reached =
      got_goal_ && distance3d(odom_position_, goal_position_) <= goal_reached_radius_;
    const bool need_fallback_path =
      no_frontier_count_ > 0 ||
      (goal_reached && last_path_status_ != "FOLLOWING") ||
      short_path_loop || coverage_stalled || motion_stalled;
    if (!completionCriteriaMet() && need_fallback_path) {
      if (!maybePublishFallbackPath()) {
        state = "EXPLORATION_STALLED";
      } else if (short_path_loop) {
        state = "SHORT_PATH_FALLBACK";
      } else if (coverage_stalled) {
        state = "COVERAGE_STALL_FALLBACK";
      } else if (motion_stalled) {
        state = "MOTION_STALL_FALLBACK";
      }
    }

    const double runtime = (now() - start_time_).seconds();
    if (runtime >= max_runtime_sec_ || cycle_count_ >= static_cast<std::size_t>(max_cycles_)) {
      state = completionCriteriaMet() ? "EXPLORATION_COMPLETE" : "EXPLORATION_RUNTIME_LIMIT";
    }

    std_msgs::msg::String state_msg;
    state_msg.data = state;
    state_pub_->publish(state_msg);

    std_msgs::msg::String summary_msg;
    summary_msg.data = summaryJson(state, runtime);
    summary_pub_->publish(summary_msg);

    RCLCPP_INFO_THROTTLE(
      get_logger(), *get_clock(), 2000,
      "EXPLORATION_MANAGER state=%s coverage=%.3f cycles=%zu goals=%zu replans=%zu trail_points=%zu",
      state.c_str(), coverage_, cycle_count_, goal_count_, replan_count_, trail_points_);
  }

  std::string summaryJson(const std::string & state, const double runtime) const
  {
    std::ostringstream ss;
    ss.setf(std::ios::fixed);
    ss.precision(3);
    ss << "{"
       << "\"state\":\"" << state << "\","
       << "\"coverage\":" << coverage_ << ","
       << "\"unknown_voxels\":" << unknown_voxels_ << ","
       << "\"cycle_count\":" << cycle_count_ << ","
       << "\"goal_count\":" << goal_count_ << ","
       << "\"replan_count\":" << replan_count_ << ","
       << "\"fallback_goal_count\":" << fallback_goal_count_ << ","
       << "\"short_path_reject_count\":" << short_path_reject_count_ << ","
       << "\"consecutive_short_path_replans\":" << consecutive_short_path_replans_ << ","
       << "\"trail_points\":" << trail_points_ << ","
       << "\"trail_length\":" << trail_length_ << ","
       << "\"runtime_sec\":" << runtime << ","
       << "\"last_planner_status\":\"" << last_planner_status_ << "\""
       << "}";
    return ss.str();
  }

  geometry_msgs::msg::Point makePoint(const double x, const double y, const double z) const
  {
    geometry_msgs::msg::Point p;
    p.x = x;
    p.y = y;
    p.z = z;
    return p;
  }

  bool maybePublishFallbackPath()
  {
    if (!got_odom_ || fallback_goal_index_ >= fallback_goals_.size()) {
      return false;
    }
    if (last_path_status_ == "FOLLOWING") {
      return true;
    }
    if ((now() - last_fallback_publish_time_).seconds() < 2.0) {
      return true;
    }

    const auto published_goal_index = fallback_goal_index_;
    auto target = fallback_goals_[fallback_goal_index_];
    while (distance3d(odom_position_, target) < fallback_goal_min_distance_) {
      ++fallback_goal_index_;
      ++cycle_count_;
      if (fallback_goal_index_ >= fallback_goals_.size()) {
        return false;
      }
      target = fallback_goals_[fallback_goal_index_];
    }

    const auto stamp = now();
    geometry_msgs::msg::PoseStamped start;
    start.header.frame_id = "map";
    start.header.stamp = stamp;
    start.pose.position = odom_position_;
    start.pose.orientation.w = 1.0;

    geometry_msgs::msg::PoseStamped goal = start;
    goal.pose.position = target;

    nav_msgs::msg::Path path;
    path.header = start.header;
    path.poses.push_back(start);
    path.poses.push_back(goal);

    goal_pub_->publish(goal);
    waypoint_pub_->publish(goal);
    global_path_pub_->publish(path);
    smoothed_path_pub_->publish(path);
    last_fallback_publish_time_ = stamp;
    ++fallback_goal_count_;
    ++fallback_goal_index_;
    consecutive_short_path_replans_ = 0;
    RCLCPP_INFO(
      get_logger(), "EXPLORATION_FALLBACK_PATH goal_index=%zu x=%.2f y=%.2f z=%.2f coverage=%.3f",
      published_goal_index, target.x, target.y, target.z, coverage_);
    return true;
  }

  double pathLength(const nav_msgs::msg::Path & path) const
  {
    double length = 0.0;
    for (std::size_t i = 1; i < path.poses.size(); ++i) {
      length += distance3d(path.poses[i - 1].pose.position, path.poses[i].pose.position);
    }
    return length;
  }

  bool completionCriteriaMet() const
  {
    return coverage_ >= coverage_target_ ||
           (!last_metrics_.empty() && unknown_voxels_ <= 0.0);
  }

  double coverage_target_{0.60};
  std::string exploration_variant_{"small"};
  double goal_reached_radius_{0.5};
  int max_cycles_{10};
  double max_runtime_sec_{120.0};
  int min_goals_before_complete_{3};
  int min_fallback_goals_before_complete_{3};
  int max_short_path_replans_{3};
  double coverage_stall_timeout_sec_{5.0};
  double coverage_min_delta_{0.02};
  double motion_stall_timeout_sec_{5.0};
  double motion_min_delta_{0.2};
  double fallback_goal_min_distance_{1.2};
  bool got_odom_{false};
  bool got_goal_{false};
  double coverage_{0.0};
  double unknown_voxels_{1.0};
  double last_coverage_progress_value_{0.0};
  double trail_length_{0.0};
  double last_motion_progress_length_{0.0};
  std::size_t cycle_count_{0};
  std::size_t goal_count_{0};
  std::size_t replan_count_{0};
  std::size_t fallback_goal_count_{0};
  std::size_t short_path_reject_count_{0};
  std::size_t consecutive_short_path_replans_{0};
  std::size_t fallback_goal_index_{0};
  std::size_t no_frontier_count_{0};
  std::size_t trail_points_{0};
  rclcpp::Time start_time_;
  geometry_msgs::msg::Point odom_position_;
  geometry_msgs::msg::Point goal_position_;
  std::vector<geometry_msgs::msg::Point> goal_history_;
  std::vector<geometry_msgs::msg::Point> fallback_goals_;
  std::string last_metrics_;
  std::string last_planner_status_;
  std::string last_path_status_;
  rclcpp::Time last_fallback_publish_time_{0, 0, RCL_ROS_TIME};
  rclcpp::Time last_coverage_progress_time_{0, 0, RCL_ROS_TIME};
  rclcpp::Time last_motion_progress_time_{0, 0, RCL_ROS_TIME};

  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr goal_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr status_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr path_status_sub_;
  rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr trail_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr metrics_sub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr state_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr summary_pub_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr goal_pub_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr waypoint_pub_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr global_path_pub_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr smoothed_path_pub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<ExplorationManagerNode>());
  rclcpp::shutdown();
  return 0;
}
