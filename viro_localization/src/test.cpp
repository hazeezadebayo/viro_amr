#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <viro_nav_msgs/srv/get_map.hpp>
#include <chrono>
#include <thread>

using namespace std::chrono_literals;

class ViroLocalizationTest : public rclcpp::Node
{
public:
  ViroLocalizationTest() : Node("viro_localization_test")
  {
    RCLCPP_INFO(this->get_logger(), "Starting ViroLocalization API Validation Test");

    // Provide get_map service
    map_service_ = this->create_service<viro_nav_msgs::srv::GetMap>(
      "/get_map",
      std::bind(&ViroLocalizationTest::handle_get_map, this, std::placeholders::_1, std::placeholders::_2));

    // Publisher for Scan
    scan_pub_ = this->create_publisher<sensor_msgs::msg::LaserScan>("/scan", 10);

    // Subscriber for MCL Pose
    pose_sub_ = this->create_subscription<geometry_msgs::msg::PoseStamped>(
      "/mcl_pose", 10, [this](const geometry_msgs::msg::PoseStamped::SharedPtr msg) {
        (void)msg;
        if (!mcl_passed_) RCLCPP_INFO(this->get_logger(), "Received MCL Pose!");
        mcl_passed_ = true;
      });

    // Subscriber for VIO Pose
    vio_sub_ = this->create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(
      "/vio_pose", 10, [this](const geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr msg) {
        (void)msg;
        if (!vio_passed_) RCLCPP_INFO(this->get_logger(), "Received VIO Pose!");
        vio_passed_ = true;
      });

    // Subscriber for Lidar Odom
    lidar_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
      "/lidar_odom", 10, [this](const nav_msgs::msg::Odometry::SharedPtr msg) {
        (void)msg;
        if (!lidar_passed_) RCLCPP_INFO(this->get_logger(), "Received Lidar Odom!");
        lidar_passed_ = true;
      });

    timer_ = this->create_wall_timer(100ms, std::bind(&ViroLocalizationTest::publish_data, this));
  }

  bool is_passed() const { return mcl_passed_ && vio_passed_ && lidar_passed_; }

private:
  void handle_get_map(
    const std::shared_ptr<viro_nav_msgs::srv::GetMap::Request> request,
    std::shared_ptr<viro_nav_msgs::srv::GetMap::Response> response)
  {
    (void)request;
    RCLCPP_INFO(this->get_logger(), "Providing dummy map for test");
    response->map.info.resolution = 0.05;
    response->map.info.width = 100;
    response->map.info.height = 100;
    response->map.data.assign(100 * 100, 0); // Empty map
    map_provided_ = true;
  }

  void publish_data()
  {
    if (!map_provided_) return;

    auto scan = sensor_msgs::msg::LaserScan();
    scan.header.stamp = this->now();
    scan.header.frame_id = "base_footprint";
    scan.angle_min = -1.57;
    scan.angle_max = 1.57;
    scan.angle_increment = 0.01;
    scan.range_min = 0.1;
    scan.range_max = 10.0;
    scan.ranges.assign(314, 1.0); // Dummy scan at 1m
    scan_pub_->publish(scan);
  }

  rclcpp::Service<viro_nav_msgs::srv::GetMap>::SharedPtr map_service_;
  rclcpp::Publisher<sensor_msgs::msg::LaserScan>::SharedPtr scan_pub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr pose_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr vio_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr lidar_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
  bool map_provided_ = false;
  bool mcl_passed_ = false;
  bool vio_passed_ = false;
  bool lidar_passed_ = false;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<ViroLocalizationTest>();

  RCLCPP_INFO(node->get_logger(), "Waiting for API validation (timeout 60s)...");
  
  auto start = std::chrono::steady_clock::now();
  while (rclcpp::ok() && !node->is_passed()) {
    rclcpp::spin_some(node);
    if (std::chrono::steady_clock::now() - start > 60s) {
      RCLCPP_ERROR(node->get_logger(), "Test timed out!");
      break;
    }
    std::this_thread::sleep_for(100ms);
  }

  if (node->is_passed()) {
    RCLCPP_INFO(node->get_logger(), "ViroLocalization API Validation PASSED!");
  }

  rclcpp::shutdown();
  return node->is_passed() ? 0 : 1;
}
