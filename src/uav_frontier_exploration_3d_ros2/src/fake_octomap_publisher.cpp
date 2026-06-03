#include <chrono>

#include <octomap/OcTree.h>
#include <octomap_msgs/conversions.h>
#include <octomap_msgs/msg/octomap.hpp>
#include <rclcpp/rclcpp.hpp>

using namespace std::chrono_literals;

class FakeOctomapPublisher : public rclcpp::Node
{
public:
  FakeOctomapPublisher()
  : Node("fake_octomap_publisher")
  {
    publisher_ = create_publisher<octomap_msgs::msg::Octomap>(
      "/octomap_binary", rclcpp::QoS(1).transient_local().reliable());
    buildMap();
    timer_ = create_wall_timer(1s, std::bind(&FakeOctomapPublisher::publishMap, this));
  }

private:
  void buildMap()
  {
    tree_ = std::make_unique<octomap::OcTree>(0.3);

    for (double x = -0.6; x <= 6.0; x += 0.3) {
      for (double y = -0.9; y <= 0.9; y += 0.3) {
        for (double z = 0.6; z <= 1.5; z += 0.3) {
          tree_->updateNode(octomap::point3d(x, y, z), false);
        }
      }
    }

    for (double y = 1.2; y <= 1.8; y += 0.3) {
      for (double z = 0.6; z <= 1.8; z += 0.3) {
        tree_->updateNode(octomap::point3d(3.0, y, z), true);
      }
    }
    for (double y = -1.8; y <= -1.2; y += 0.3) {
      for (double z = 0.6; z <= 1.8; z += 0.3) {
        tree_->updateNode(octomap::point3d(4.5, y, z), true);
      }
    }

    tree_->updateInnerOccupancy();
  }

  void publishMap()
  {
    octomap_msgs::msg::Octomap msg;
    if (!octomap_msgs::binaryMapToMsg(*tree_, msg)) {
      RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 5000, "Failed to convert fake octomap");
      return;
    }

    msg.header.stamp = now();
    msg.header.frame_id = "map";
    publisher_->publish(msg);
    RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 2000, "Publishing fake octomap");
  }

  std::unique_ptr<octomap::OcTree> tree_;
  rclcpp::Publisher<octomap_msgs::msg::Octomap>::SharedPtr publisher_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<FakeOctomapPublisher>());
  rclcpp::shutdown();
  return 0;
}
