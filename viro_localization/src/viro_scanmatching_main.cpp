#include "viro_localization/viro_scanmatching.hpp"
#include <rclcpp/rclcpp.hpp>

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::NodeOptions options;
  auto node = std::make_shared<viro_nav::ViroScanMatching>(options);
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
