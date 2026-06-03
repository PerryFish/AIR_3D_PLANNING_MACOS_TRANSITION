#include <algorithm>
#include <chrono>
#include <cmath>
#include <deque>
#include <memory>
#include <string>

#include <gazebo_msgs/msg/entity_state.hpp>
#include <gazebo_msgs/srv/set_entity_state.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <nav_msgs/msg/path.hpp>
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

class GazeboModelPoseSync : public rclcpp::Node
{
public:
  GazeboModelPoseSync()
  : Node("gazebo_model_pose_sync")
  {
    model_name_ = declare_parameter<std::string>("model_name", "simple_uav");
    service_name_ = declare_parameter<std::string>("service_name", "/gazebo/set_entity_state");
    sync_rate_hz_ = declare_parameter<double>("sync_rate_hz", 20.0);
    max_path_points_ = declare_parameter<int>("max_path_points", 3000);

    pose_sub_ = create_subscription<geometry_msgs::msg::PoseStamped>(
      "/simulated_uav_pose", rclcpp::QoS(10),
      [this](const geometry_msgs::msg::PoseStamped::SharedPtr msg) {
        latest_pose_ = *msg;
        got_pose_ = true;
      });

    confirmed_pose_pub_ = create_publisher<geometry_msgs::msg::PoseStamped>(
      "/gazebo_model_pose", rclcpp::QoS(10));
    confirmed_path_pub_ = create_publisher<nav_msgs::msg::Path>(
      "/gazebo_model_path", rclcpp::QoS(10));
    status_pub_ = create_publisher<std_msgs::msg::String>(
      "/gazebo_model_sync_status", rclcpp::QoS(10));

    set_entity_client_ = create_client<gazebo_msgs::srv::SetEntityState>(service_name_);

    const auto period = std::chrono::duration<double>(1.0 / std::max(sync_rate_hz_, 1.0));
    timer_ = create_wall_timer(
      std::chrono::duration_cast<std::chrono::nanoseconds>(period),
      std::bind(&GazeboModelPoseSync::syncOnce, this));

    RCLCPP_INFO(
      get_logger(), "gazebo_model_pose_sync started model_name=%s service=%s",
      model_name_.c_str(), service_name_.c_str());
  }

private:
  void publishStatus(const std::string & text)
  {
    std_msgs::msg::String msg;
    msg.data = text;
    status_pub_->publish(msg);
  }

  void syncOnce()
  {
    if (!got_pose_) {
      return;
    }

    if (!set_entity_client_->service_is_ready()) {
      if ((now() - last_wait_log_).seconds() > 1.0) {
        RCLCPP_WARN(
          get_logger(), "waiting for %s model_name=%s",
          service_name_.c_str(), model_name_.c_str());
        publishStatus("GAZEBO_MODEL_SYNC_WAITING");
        last_wait_log_ = now();
      }
      return;
    }

    if (!announced_ready_) {
      RCLCPP_INFO(get_logger(), "GAZEBO_MODEL_SYNC_READY model_name=%s", model_name_.c_str());
      publishStatus("GAZEBO_MODEL_SYNC_READY");
      announced_ready_ = true;
    }

    if (request_in_flight_) {
      return;
    }

    auto request = std::make_shared<gazebo_msgs::srv::SetEntityState::Request>();
    request->state.name = model_name_;
    request->state.pose = latest_pose_.pose;
    request->state.reference_frame = "world";

    request_in_flight_ = true;
    const auto requested_pose = latest_pose_;
    auto future = set_entity_client_->async_send_request(
      request,
      [this, requested_pose](
        rclcpp::Client<gazebo_msgs::srv::SetEntityState>::SharedFuture result) {
        request_in_flight_ = false;
        if (!result.get()->success) {
          RCLCPP_ERROR(
            get_logger(), "GAZEBO_MODEL_SYNC_FAIL model_name=%s service rejected request",
            model_name_.c_str());
          publishStatus("GAZEBO_MODEL_SYNC_FAIL");
          return;
        }

        publishConfirmedPose(requested_pose);
      });
    (void)future;
  }

  void publishConfirmedPose(const geometry_msgs::msg::PoseStamped & requested_pose)
  {
    auto confirmed_pose = requested_pose;
    confirmed_pose.header.stamp = now();
    confirmed_pose.header.frame_id = "map";
    confirmed_pose_pub_->publish(confirmed_pose);

    if (!got_initial_model_pose_) {
      initial_model_position_ = confirmed_pose.pose.position;
      got_initial_model_pose_ = true;
    }
    model_distance_ = std::max(
      model_distance_, distance3d(initial_model_position_, confirmed_pose.pose.position));

    if (model_path_.empty() ||
      distance3d(model_path_.back().pose.position, confirmed_pose.pose.position) > 0.02)
    {
      model_path_.push_back(confirmed_pose);
      while (static_cast<int>(model_path_.size()) > max_path_points_) {
        model_path_.pop_front();
      }
    }

    nav_msgs::msg::Path path;
    path.header.stamp = confirmed_pose.header.stamp;
    path.header.frame_id = "map";
    path.poses.assign(model_path_.begin(), model_path_.end());
    confirmed_path_pub_->publish(path);

    if ((now() - last_sync_log_).seconds() > 1.0) {
      RCLCPP_INFO(
        get_logger(), "GAZEBO_MODEL_MOVED model_name=%s x=%.2f y=%.2f z=%.2f distance=%.2f",
        model_name_.c_str(), confirmed_pose.pose.position.x, confirmed_pose.pose.position.y,
        confirmed_pose.pose.position.z, model_distance_);
      publishStatus("GAZEBO_MODEL_MOVED");
      last_sync_log_ = now();
    }
  }

  std::string model_name_;
  std::string service_name_;
  double sync_rate_hz_{20.0};
  int max_path_points_{3000};
  bool got_pose_{false};
  bool announced_ready_{false};
  bool request_in_flight_{false};
  bool got_initial_model_pose_{false};
  double model_distance_{0.0};
  rclcpp::Time last_wait_log_{0, 0, RCL_ROS_TIME};
  rclcpp::Time last_sync_log_{0, 0, RCL_ROS_TIME};
  geometry_msgs::msg::PoseStamped latest_pose_;
  geometry_msgs::msg::Point initial_model_position_;
  std::deque<geometry_msgs::msg::PoseStamped> model_path_;

  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr pose_sub_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr confirmed_pose_pub_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr confirmed_path_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_pub_;
  rclcpp::Client<gazebo_msgs::srv::SetEntityState>::SharedPtr set_entity_client_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<GazeboModelPoseSync>());
  rclcpp::shutdown();
  return 0;
}
