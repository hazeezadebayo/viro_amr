#include <rclcpp/rclcpp.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include "viro_nav_msgs/srv/get_path.hpp"
#include <chrono>

using namespace std::chrono_literals;

class ViroPlannerTest : public rclcpp::Node
{
public:
  ViroPlannerTest() : Node("viro_planner_test")
  {
    RCLCPP_INFO(this->get_logger(), "Starting ViroPlanner API Validation Test");

    // Publishers
    map_pub_ = this->create_publisher<nav_msgs::msg::OccupancyGrid>("costmap_2d", rclcpp::QoS(1).transient_local());
    
    // Service Client
    client_ = this->create_client<viro_nav_msgs::srv::GetPath>("get_path");

    timer_ = this->create_wall_timer(1s, std::bind(&ViroPlannerTest::test_api, this));
  }

  bool is_passed() const { return test_passed_; }

private:
  void test_api()
  {
    if (!sent_map_) {
      auto map = nav_msgs::msg::OccupancyGrid();
      map.header.stamp = this->now();
      map.header.frame_id = "map";
      map.info.resolution = 0.05;
      map.info.width = 10;
      map.info.height = 10;
      map.data.assign(10 * 10, 0);
      map_pub_->publish(map);
      sent_map_ = true;
      return;
    }

    if (!client_->wait_for_service(1s)) {
      RCLCPP_INFO(this->get_logger(), "Waiting for service...");
      return;
    }

    auto request = std::make_shared<viro_nav_msgs::srv::GetPath::Request>();
    request->start.header.frame_id = "map";
    request->goal.header.frame_id = "map";
    request->goal.pose.position.x = 2.0;
    request->goal.pose.position.y = 2.0;

    auto result = client_->async_send_request(request, [this](rclcpp::Client<viro_nav_msgs::srv::GetPath>::SharedFuture future) {
      auto response = future.get();
      RCLCPP_INFO(this->get_logger(), "Received Path with %zu poses", response->path.poses.size());
      test_passed_ = true;
    });
    
    timer_->cancel();
  }

  rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr map_pub_;
  rclcpp::Client<viro_nav_msgs::srv::GetPath>::SharedPtr client_;
  rclcpp::TimerBase::SharedPtr timer_;
  bool sent_map_ = false;
  bool test_passed_ = false;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<ViroPlannerTest>();

  RCLCPP_INFO(node->get_logger(), "Executing API validation (timeout 10s)...");
  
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
    RCLCPP_INFO(node->get_logger(), "ViroPlanner API Validation PASSED!");
  }

  rclcpp::shutdown();
  return node->is_passed() ? 0 : 1;
}
