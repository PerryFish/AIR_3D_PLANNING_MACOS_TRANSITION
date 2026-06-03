#include <algorithm>
#include <cmath>
#include <deque>
#include <mutex>
#include <string>

#include <gazebo/common/Plugin.hh>
#include <gazebo/physics/World.hh>
#include <gazebo/physics/Model.hh>
#include <gazebo_ros/node.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <ignition/math/Pose3.hh>
#include <nav_msgs/msg/path.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>

namespace gazebo
{
class GazeboModelPoseSyncPlugin : public WorldPlugin
{
public:
  void Load(physics::WorldPtr world, sdf::ElementPtr sdf) override
  {
    world_ = world;
    node_ = gazebo_ros::Node::Get(sdf, "gazebo_model_pose_sync");
    if (!node_) {
      gzerr << "gazebo_model_pose_sync failed to create ROS node\n";
      return;
    }

    if (sdf->HasElement("model_name")) {
      model_name_ = sdf->Get<std::string>("model_name");
    }

    pose_sub_ = node_->create_subscription<geometry_msgs::msg::PoseStamped>(
      "/simulated_uav_pose", rclcpp::QoS(10),
      [this](const geometry_msgs::msg::PoseStamped::SharedPtr msg) {
        std::lock_guard<std::mutex> lock(mutex_);
        latest_pose_ = *msg;
        got_pose_ = true;
      });
    confirmed_pose_pub_ = node_->create_publisher<geometry_msgs::msg::PoseStamped>(
      "/gazebo_model_pose", rclcpp::QoS(10));
    confirmed_path_pub_ = node_->create_publisher<nav_msgs::msg::Path>(
      "/gazebo_model_path", rclcpp::QoS(10));
    status_pub_ = node_->create_publisher<std_msgs::msg::String>(
      "/gazebo_model_sync_status", rclcpp::QoS(10));

    update_connection_ = event::Events::ConnectWorldUpdateBegin(
      std::bind(&GazeboModelPoseSyncPlugin::OnUpdate, this));

    PublishStatus("GAZEBO_MODEL_SYNC_READY");
    RCLCPP_INFO(
      node_->get_logger(), "GAZEBO_MODEL_SYNC_READY model_name=%s method=ModelPlugin::SetWorldPose",
      model_name_.c_str());
  }

private:
  void OnUpdate()
  {
    if (!node_ || !world_) {
      return;
    }

    if (!model_) {
      model_ = world_->ModelByName(model_name_);
      if (!model_) {
        if ((node_->now() - last_model_wait_log_time_).seconds() > 1.0) {
          RCLCPP_WARN(
            node_->get_logger(), "GAZEBO_MODEL_SYNC_WAITING_FOR_MODEL model_name=%s",
            model_name_.c_str());
          last_model_wait_log_time_ = node_->now();
        }
        return;
      }
    }

    geometry_msgs::msg::PoseStamped target_pose;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (!got_pose_) {
        return;
      }
      target_pose = latest_pose_;
    }

    const auto & p = target_pose.pose.position;
    const auto & q = target_pose.pose.orientation;
    ignition::math::Quaterniond orientation(q.w, q.x, q.y, q.z);
    ignition::math::Pose3d gazebo_pose(p.x, p.y, p.z, orientation.Roll(), orientation.Pitch(), orientation.Yaw());
    model_->SetWorldPose(gazebo_pose);

    geometry_msgs::msg::PoseStamped confirmed;
    confirmed.header.stamp = node_->now();
    confirmed.header.frame_id = "map";
    const auto actual_pose = model_->WorldPose();
    confirmed.pose.position.x = actual_pose.Pos().X();
    confirmed.pose.position.y = actual_pose.Pos().Y();
    confirmed.pose.position.z = actual_pose.Pos().Z();
    confirmed.pose.orientation.x = actual_pose.Rot().X();
    confirmed.pose.orientation.y = actual_pose.Rot().Y();
    confirmed.pose.orientation.z = actual_pose.Rot().Z();
    confirmed.pose.orientation.w = actual_pose.Rot().W();
    confirmed_pose_pub_->publish(confirmed);

    if (!got_initial_pose_) {
      initial_position_ = confirmed.pose.position;
      got_initial_pose_ = true;
    }
    const double moved = Distance(initial_position_, confirmed.pose.position);
    model_distance_ = std::max(model_distance_, moved);

    if (model_path_.empty() ||
      Distance(model_path_.back().pose.position, confirmed.pose.position) > 0.02)
    {
      model_path_.push_back(confirmed);
      while (model_path_.size() > 3000) {
        model_path_.pop_front();
      }
    }

    nav_msgs::msg::Path path;
    path.header = confirmed.header;
    path.poses.assign(model_path_.begin(), model_path_.end());
    confirmed_path_pub_->publish(path);

    if ((node_->now() - last_log_time_).seconds() > 1.0) {
      RCLCPP_INFO(
        node_->get_logger(), "GAZEBO_MODEL_MOVED model_name=%s x=%.2f y=%.2f z=%.2f distance=%.2f",
        model_name_.c_str(), confirmed.pose.position.x, confirmed.pose.position.y,
        confirmed.pose.position.z, model_distance_);
      PublishStatus("GAZEBO_MODEL_MOVED");
      last_log_time_ = node_->now();
    }
  }

  static double Distance(
    const geometry_msgs::msg::Point & a,
    const geometry_msgs::msg::Point & b)
  {
    const double dx = b.x - a.x;
    const double dy = b.y - a.y;
    const double dz = b.z - a.z;
    return std::sqrt(dx * dx + dy * dy + dz * dz);
  }

  void PublishStatus(const std::string & status)
  {
    std_msgs::msg::String msg;
    msg.data = status;
    status_pub_->publish(msg);
  }

  physics::WorldPtr world_;
  physics::ModelPtr model_;
  gazebo_ros::Node::SharedPtr node_;
  event::ConnectionPtr update_connection_;
  std::string model_name_{"simple_uav"};
  std::mutex mutex_;
  bool got_pose_{false};
  bool got_initial_pose_{false};
  double model_distance_{0.0};
  rclcpp::Time last_log_time_{0, 0, RCL_ROS_TIME};
  rclcpp::Time last_model_wait_log_time_{0, 0, RCL_ROS_TIME};
  geometry_msgs::msg::PoseStamped latest_pose_;
  geometry_msgs::msg::Point initial_position_;
  std::deque<geometry_msgs::msg::PoseStamped> model_path_;

  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr pose_sub_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr confirmed_pose_pub_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr confirmed_path_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_pub_;
};

GZ_REGISTER_WORLD_PLUGIN(GazeboModelPoseSyncPlugin)
}  // namespace gazebo
