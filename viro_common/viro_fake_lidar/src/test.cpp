#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"

class ScanTester : public rclcpp::Node
{
public:
  ScanTester() : Node("fake_lidar_tester")
  {
    subscription_ = this->create_subscription<sensor_msgs::msg::LaserScan>(
      "scan", 10, std::bind(&ScanTester::topic_callback, this, std::placeholders::_1));
    RCLCPP_INFO(this->get_logger(), "Scan Tester initialized. Listening to /scan...");
  }

private:
  void topic_callback(const sensor_msgs::msg::LaserScan::SharedPtr msg)
  {
    int mid = msg->ranges.size() / 2;
    RCLCPP_INFO(this->get_logger(), "Scan Received: [%zu beams] | Center beam range: %.2f m", 
                msg->ranges.size(), msg->ranges[mid]);
  }
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr subscription_;
};

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<ScanTester>());
  rclcpp::shutdown();
  return 0;
}
