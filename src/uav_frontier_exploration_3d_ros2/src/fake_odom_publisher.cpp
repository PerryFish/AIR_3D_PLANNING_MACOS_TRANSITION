#include <chrono>

#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>

using namespace std::chrono_literals;

class FakeOdomPublisher : public rclcpp::Node
{
public:
  FakeOdomPublisher()
  : Node("fake_odom_publisher")
  {
    publisher_ = create_publisher<nav_msgs::msg::Odometry>("/odom", rclcpp::QoS(10));
    timer_ = create_wall_timer(100ms, std::bind(&FakeOdomPublisher::publishOdom, this));
  }

private:
  void publishOdom()
  {
    nav_msgs::msg::Odometry odom;
    odom.header.stamp = now();
    odom.header.frame_id = "map";
    odom.child_frame_id = "base_link";
    odom.pose.pose.position.x = 0.0;
    odom.pose.pose.position.y = 0.0;
    odom.pose.pose.position.z = 1.0;
    odom.pose.pose.orientation.w = 1.0;
    publisher_->publish(odom);
    RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 2000, "Publishing fake odom");
  }

  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr publisher_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<FakeOdomPublisher>());
  rclcpp::shutdown();
  return 0;
}
