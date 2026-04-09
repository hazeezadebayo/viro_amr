#include <rclcpp/rclcpp.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <chrono>

using namespace std::chrono_literals;

class ViroControllerTest : public rclcpp::Node
{
public:
  ViroControllerTest() : Node("viro_controller_test")
  {
    RCLCPP_INFO(this->get_logger(), "Starting ViroController API Validation Test");

    // Publishers
    odom_pub_ = this->create_publisher<nav_msgs::msg::Odometry>("odom", 10);
    path_pub_ = this->create_publisher<nav_msgs::msg::Path>("plan_path", 10);

    // Subscriber
    cmd_vel_sub_ = this->create_subscription<geometry_msgs::msg::Twist>(
      "cmd_vel", 10, [this](const geometry_msgs::msg::Twist::SharedPtr msg) {
        RCLCPP_INFO(this->get_logger(), "Received CmdVel: linear=%f, angular=%f", msg->linear.x, msg->angular.z);
        test_passed_ = true;
      });

    timer_ = this->create_wall_timer(500ms, std::bind(&ViroControllerTest::publish_data, this));
  }

  bool is_passed() const { return test_passed_; }

private:
  void publish_data()
  {
    auto odom = nav_msgs::msg::Odometry();
    odom.header.stamp = this->now();
    odom.header.frame_id = "odom";
    odom.child_frame_id = "base_footprint";
    odom.pose.pose.position.x = 0.0;
    odom.pose.pose.position.y = 0.0;
    odom.pose.pose.orientation.w = 1.0;
    odom_pub_->publish(odom);

    auto path = nav_msgs::msg::Path();
    path.header.stamp = this->now();
    path.header.frame_id = "map";
    geometry_msgs::msg::PoseStamped p;
    p.pose.position.x = 1.0;
    p.pose.position.y = 0.0;
    path.poses.push_back(p);
    path_pub_->publish(path);
  }

  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr path_pub_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
  bool test_passed_ = false;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<ViroControllerTest>();

  RCLCPP_INFO(node->get_logger(), "Waiting for API validation (timeout 10s)...");
  
  auto start = std::chrono::steady_clock::now();
  while (rclcpp::ok() && !node->is_passed()) {
    rclcpp::spin_some(node);
    if (std::chrono::steady_clock::now() - start > 10s) {
      RCLCPP_ERROR(node->get_logger(), "Test timed out!");
      break;
    }
    std::this_thread::sleep_for(100ms);
  }

  if (node->is_passed()) {
    RCLCPP_INFO(node->get_logger(), "ViroController API Validation PASSED!");
  }

  rclcpp::shutdown();
  return node->is_passed() ? 0 : 1;
}
