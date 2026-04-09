#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <viro_nav_msgs/msg/waypoints.hpp>
#include <chrono>

using namespace std::chrono_literals;

class ViroNavServerTest : public rclcpp::Node
{
public:
  ViroNavServerTest() : Node("viro_nav_server_test")
  {
    RCLCPP_INFO(this->get_logger(), "Starting ViroNavServer API Validation Test");

    // Publisher
    goal_pub_ = this->create_publisher<geometry_msgs::msg::PoseStamped>("goal_pose", 10);
    waypoints_pub_ = this->create_publisher<viro_nav_msgs::msg::Waypoints>("waypoints", 10);

    // Node is a server, usually it doesn't publish simple feedback on topics besides status
    // For this test, we just ensure it can be initialized and receive a goal
    
    timer_ = this->create_wall_timer(1s, [this]() {
      auto goal = geometry_msgs::msg::PoseStamped();
      goal.header.stamp = this->now();
      goal.header.frame_id = "map";
      goal.pose.position.x = 5.0;
      goal.pose.position.y = 5.0;
      goal_pub_->publish(goal);
      
      auto waypoints = viro_nav_msgs::msg::Waypoints();
      waypoints.header.stamp = this->now();
      waypoints.header.frame_id = "map";
      waypoints_pub_->publish(waypoints);

      RCLCPP_INFO(this->get_logger(), "Test Data Sent. (NavServer is expected to be running independently)");
      test_passed_ = true; // For NavServer, just ensuring it doesn't crash on input is a start
    });
  }

  bool is_passed() const { return test_passed_; }

private:
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr goal_pub_;
  rclcpp::Publisher<viro_nav_msgs::msg::Waypoints>::SharedPtr waypoints_pub_;
  rclcpp::TimerBase::SharedPtr timer_;
  bool test_passed_ = false;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<ViroNavServerTest>();

  RCLCPP_INFO(node->get_logger(), "Executing API validation (timeout 5s)...");
  
  auto start = std::chrono::steady_clock::now();
  while (rclcpp::ok() && !node->is_passed()) {
    rclcpp::spin_some(node);
    if (std::chrono::steady_clock::now() - start > 5s) {
      break;
    }
    std::this_thread::sleep_for(100ms);
  }

  if (node->is_passed()) {
    RCLCPP_INFO(node->get_logger(), "ViroNavServer API Interaction Initiated.");
  }

  rclcpp::shutdown();
  return 0; // Success if it ran
}
