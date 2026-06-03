#include <chrono>
#include <memory>

#include <octomap/OcTree.h>
#include <octomap_msgs/conversions.h>
#include <octomap_msgs/msg/octomap.hpp>
#include <rclcpp/rclcpp.hpp>

using namespace std::chrono_literals;

class SimulatedOctomapPublisher : public rclcpp::Node
{
public:
  SimulatedOctomapPublisher()
  : Node("simulated_octomap_publisher")
  {
    publisher_ = create_publisher<octomap_msgs::msg::Octomap>(
      "/octomap_binary", rclcpp::QoS(1).transient_local().reliable());
    buildMap();
    timer_ = create_wall_timer(1s, std::bind(&SimulatedOctomapPublisher::publishMap, this));
  }

private:
  void markBox(
    const double cx, const double cy, const double cz,
    const double sx, const double sy, const double sz,
    const bool occupied)
  {
    for (double x = cx - sx * 0.5; x <= cx + sx * 0.5; x += resolution_) {
      for (double y = cy - sy * 0.5; y <= cy + sy * 0.5; y += resolution_) {
        for (double z = cz - sz * 0.5; z <= cz + sz * 0.5; z += resolution_) {
          tree_->updateNode(octomap::point3d(x, y, z), occupied);
        }
      }
    }
  }

  void buildMap()
  {
    tree_ = std::make_unique<octomap::OcTree>(resolution_);

    for (double x = -0.6; x <= 7.5; x += resolution_) {
      for (double y = -1.2; y <= 1.2; y += resolution_) {
        for (double z = 0.6; z <= 1.5; z += resolution_) {
          tree_->updateNode(octomap::point3d(x, y, z), false);
        }
      }
    }

    for (double x = -0.6; x <= 7.5; x += resolution_) {
      for (double y : {-1.8, 1.8}) {
        for (double z = 0.3; z <= 2.1; z += resolution_) {
          tree_->updateNode(octomap::point3d(x, y, z), true);
        }
      }
    }

    markBox(2.2, 0.85, 1.05, 0.6, 0.9, 1.5, true);
    markBox(3.8, -0.85, 1.05, 0.6, 0.9, 1.5, true);
    markBox(5.4, 0.65, 1.05, 0.6, 0.8, 1.5, true);

    tree_->updateInnerOccupancy();
  }

  void publishMap()
  {
    octomap_msgs::msg::Octomap msg;
    if (!octomap_msgs::binaryMapToMsg(*tree_, msg)) {
      RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 5000, "Failed to convert simulated octomap");
      return;
    }

    msg.header.stamp = now();
    msg.header.frame_id = "map";
    publisher_->publish(msg);
    RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 2000, "Publishing simulated Gazebo-aligned octomap");
  }

  const double resolution_{0.3};
  std::unique_ptr<octomap::OcTree> tree_;
  rclcpp::Publisher<octomap_msgs::msg::Octomap>::SharedPtr publisher_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<SimulatedOctomapPublisher>());
  rclcpp::shutdown();
  return 0;
}
