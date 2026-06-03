#include <chrono>
#include <cmath>
#include <cstdlib>
#include <sstream>
#include <string>
#include <vector>

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <octomap_msgs/msg/octomap.hpp>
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

class ExplorationLoopMonitor : public rclcpp::Node
{
public:
  ExplorationLoopMonitor()
  : Node("exploration_loop_monitor")
  {
    coverage_target_ = declare_parameter<double>("coverage_target", 0.75);
    min_coverage_growth_ = declare_parameter<double>("min_coverage_growth", 0.25);
    min_goal_count_ = declare_parameter<int>("min_goal_count", 3);
    min_replan_count_ = declare_parameter<int>("min_replan_count", 3);
    min_trail_length_ = declare_parameter<double>("min_trail_length", 4.0);
    min_map_updates_ = declare_parameter<int>("min_map_updates", 5);
    stall_timeout_sec_ = declare_parameter<double>("stall_timeout_sec", 12.0);
    max_runtime_sec_ = declare_parameter<double>("max_runtime_sec", 120.0);
    max_consecutive_short_paths_ = declare_parameter<int>("max_consecutive_short_paths", 8);
    allow_completion_to_satisfy_planning_activity_ =
      declare_parameter<bool>("allow_completion_to_satisfy_planning_activity", true);

    odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
      "/odom", rclcpp::QoS(20),
      [this](const nav_msgs::msg::Odometry::SharedPtr) { got_odom_ = true; });
    map_sub_ = create_subscription<octomap_msgs::msg::Octomap>(
      "/octomap_binary", rclcpp::QoS(1).transient_local().reliable(),
      [this](const octomap_msgs::msg::Octomap::SharedPtr) {
        got_map_ = true;
        ++map_updates_;
      });
    metrics_sub_ = create_subscription<std_msgs::msg::String>(
      "/exploration_metrics", rclcpp::QoS(10),
      std::bind(&ExplorationLoopMonitor::onMetrics, this, std::placeholders::_1));
    state_sub_ = create_subscription<std_msgs::msg::String>(
      "/exploration_state", rclcpp::QoS(10),
      [this](const std_msgs::msg::String::SharedPtr msg) { last_state_ = msg->data; });
    summary_sub_ = create_subscription<std_msgs::msg::String>(
      "/exploration_summary", rclcpp::QoS(10),
      [this](const std_msgs::msg::String::SharedPtr msg) {
        fallback_count_ = static_cast<std::size_t>(
          extractNumber(msg->data, "fallback_goal_count", fallback_count_));
        short_path_reject_count_ = static_cast<std::size_t>(
          extractNumber(msg->data, "short_path_reject_count", short_path_reject_count_));
      });
    status_sub_ = create_subscription<std_msgs::msg::String>(
      "/planner_status", rclcpp::QoS(10),
      [this](const std_msgs::msg::String::SharedPtr msg) {
        last_planner_status_ = msg->data;
        if (msg->data.find("GOAL_PATH_FOUND") != std::string::npos) {
          ++replan_count_;
          if (msg->data.find("path_points=1 ") == std::string::npos) {
            consecutive_short_paths_ = 0;
          }
        }
        if (msg->data.find("PATH_TOO_SHORT") != std::string::npos ||
          msg->data.find("path_points=1 ") != std::string::npos)
        {
          ++short_path_reject_count_;
          ++consecutive_short_paths_;
        }
      });
    goal_sub_ = create_subscription<geometry_msgs::msg::PoseStamped>(
      "/exploration_goal", rclcpp::QoS(10),
      std::bind(&ExplorationLoopMonitor::onGoal, this, std::placeholders::_1));
    trail_sub_ = create_subscription<nav_msgs::msg::Path>(
      "/uav_trail", rclcpp::QoS(10),
      std::bind(&ExplorationLoopMonitor::onTrail, this, std::placeholders::_1));

    start_time_ = now();
    last_coverage_progress_time_ = start_time_;
    last_motion_progress_time_ = start_time_;
    timer_ = create_wall_timer(1s, std::bind(&ExplorationLoopMonitor::report, this));
  }

private:
  void onMetrics(const std_msgs::msg::String::SharedPtr msg)
  {
    got_metrics_ = true;
    coverage_ = extractNumber(msg->data, "coverage", coverage_);
    unknown_voxels_ = extractNumber(msg->data, "unknown_voxels", unknown_voxels_);
    mapper_cycle_count_ = static_cast<std::size_t>(extractNumber(msg->data, "cycle_count", mapper_cycle_count_));
    if (!got_initial_coverage_) {
      coverage_start_ = coverage_;
      got_initial_coverage_ = true;
    }
    coverage_final_ = std::max(coverage_final_, coverage_);
    if (coverage_final_ - last_coverage_progress_value_ >= 0.02) {
      last_coverage_progress_value_ = coverage_final_;
      last_coverage_progress_time_ = now();
    }
  }

  void onGoal(const geometry_msgs::msg::PoseStamped::SharedPtr msg)
  {
    const auto p = msg->pose.position;
    if (goals_.empty() || distance3d(goals_.back(), p) > 0.8) {
      goals_.push_back(p);
    }
  }

  void onTrail(const nav_msgs::msg::Path::SharedPtr msg)
  {
    if (msg->poses.empty()) {
      return;
    }
    got_trail_ = true;
    trail_points_ = msg->poses.size();
    trail_length_ = 0.0;
    for (std::size_t i = 1; i < msg->poses.size(); ++i) {
      trail_length_ += distance3d(msg->poses[i - 1].pose.position, msg->poses[i].pose.position);
    }
    if (trail_length_ - last_motion_progress_length_ >= 0.2) {
      last_motion_progress_length_ = trail_length_;
      last_motion_progress_time_ = now();
    }
  }

  void report()
  {
    const double growth = coverage_final_ - coverage_start_;
    const bool completion_reached =
      coverage_final_ >= coverage_target_ ||
      coverage_final_ >= 0.95 ||
      unknown_voxels_ <= 0.0 ||
      last_state_ == "EXPLORATION_COMPLETE";
    const bool basic_requirements =
      got_odom_ && got_map_ && got_metrics_ && got_trail_ &&
      map_updates_ >= static_cast<std::size_t>(min_map_updates_) &&
      goals_.size() >= static_cast<std::size_t>(min_goal_count_) &&
      trail_length_ >= min_trail_length_;
    const bool planning_activity_ok =
      replan_count_ >= static_cast<std::size_t>(min_replan_count_) ||
      (allow_completion_to_satisfy_planning_activity_ &&
      (last_state_ == "EXPLORATION_COMPLETE" ||
      unknown_voxels_ <= 0.0 ||
      coverage_final_ >= coverage_target_ ||
      coverage_final_ >= 0.95));
    RCLCPP_INFO(
      get_logger(),
      "EXPLORATION_CHECK coverage_start=%.3f coverage_final=%.3f coverage=%.3f "
      "unknown_voxels=%.0f cycles=%zu goals=%zu replans=%zu map_updates=%zu trail_length=%.2f trail_points=%zu "
      "short_path_reject_count=%zu fallback_count=%zu last_state='%s' last_status='%s'",
      coverage_start_, coverage_final_, coverage_, unknown_voxels_, mapper_cycle_count_, goals_.size(), replan_count_,
      map_updates_, trail_length_, trail_points_, short_path_reject_count_, fallback_count_,
      last_state_.c_str(), last_planner_status_.c_str());

    if (basic_requirements && completion_reached &&
      (growth >= min_coverage_growth_ || unknown_voxels_ <= 0.0 || coverage_final_ >= 0.95) &&
      planning_activity_ok)
    {
      RCLCPP_INFO(
        get_logger(),
        "EXPLORATION_LOOP_TEST_PASS coverage_start=%.3f coverage_final=%.3f cycle_count=%zu "
        "goal_count=%zu replan_count=%zu map_updates=%zu trail_length=%.2f unknown_voxels=%.0f "
        "short_path_reject_count=%zu fallback_count=%zu final_state=%s",
        coverage_start_, coverage_final_, mapper_cycle_count_, goals_.size(), replan_count_,
        map_updates_, trail_length_, unknown_voxels_, short_path_reject_count_, fallback_count_,
        last_state_.c_str());
      RCLCPP_INFO(get_logger(), "EXPLORATION_COMPLETE");
      rclcpp::shutdown();
    }

    const double runtime = (now() - start_time_).seconds();
    if (!completion_reached && last_state_ == "EXPLORATION_STALLED") {
      fail("EXPLORATION_LOOP_TEST_FAIL_STALLED");
    }
    if (!completion_reached &&
      consecutive_short_paths_ >= static_cast<std::size_t>(max_consecutive_short_paths_))
    {
      fail("EXPLORATION_LOOP_TEST_FAIL_SHORT_PATH_LOOP");
    }
    if (!completion_reached && runtime > 20.0 &&
      (now() - last_motion_progress_time_).seconds() >= stall_timeout_sec_)
    {
      fail("EXPLORATION_LOOP_TEST_FAIL_NO_MOTION");
    }
    if (!completion_reached && runtime > 20.0 &&
      (now() - last_coverage_progress_time_).seconds() >= stall_timeout_sec_)
    {
      fail("EXPLORATION_LOOP_TEST_FAIL_NO_COVERAGE_GROWTH");
    }
    if (runtime > max_runtime_sec_) {
      fail("EXPLORATION_LOOP_TEST_TIMEOUT");
    }
  }

  void fail(const std::string & label)
  {
    RCLCPP_ERROR(
      get_logger(),
      "%s coverage_start=%.3f coverage_final=%.3f goal_count=%zu replan_count=%zu "
      "map_updates=%zu trail_length=%.2f short_path_reject_count=%zu fallback_count=%zu "
      "last_state=%s last_status='%s'",
      label.c_str(), coverage_start_, coverage_final_, goals_.size(), replan_count_, map_updates_,
      trail_length_, short_path_reject_count_, fallback_count_, last_state_.c_str(),
      last_planner_status_.c_str());
    std::exit(2);
  }

  double coverage_target_{0.75};
  double min_coverage_growth_{0.25};
  int min_goal_count_{3};
  int min_replan_count_{3};
  double min_trail_length_{4.0};
  int min_map_updates_{5};
  double stall_timeout_sec_{12.0};
  double max_runtime_sec_{120.0};
  int max_consecutive_short_paths_{8};
  bool allow_completion_to_satisfy_planning_activity_{true};
  bool got_odom_{false};
  bool got_map_{false};
  bool got_metrics_{false};
  bool got_trail_{false};
  bool got_initial_coverage_{false};
  double coverage_{0.0};
  double unknown_voxels_{1.0};
  double coverage_start_{0.0};
  double coverage_final_{0.0};
  double last_coverage_progress_value_{0.0};
  double trail_length_{0.0};
  double last_motion_progress_length_{0.0};
  std::size_t mapper_cycle_count_{0};
  std::size_t map_updates_{0};
  std::size_t replan_count_{0};
  std::size_t short_path_reject_count_{0};
  std::size_t consecutive_short_paths_{0};
  std::size_t fallback_count_{0};
  std::size_t trail_points_{0};
  std::vector<geometry_msgs::msg::Point> goals_;
  std::string last_state_;
  std::string last_planner_status_;
  rclcpp::Time start_time_;
  rclcpp::Time last_coverage_progress_time_{0, 0, RCL_ROS_TIME};
  rclcpp::Time last_motion_progress_time_{0, 0, RCL_ROS_TIME};

  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<octomap_msgs::msg::Octomap>::SharedPtr map_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr metrics_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr state_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr summary_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr status_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr goal_sub_;
  rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr trail_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<ExplorationLoopMonitor>());
  rclcpp::shutdown();
  return 0;
}
