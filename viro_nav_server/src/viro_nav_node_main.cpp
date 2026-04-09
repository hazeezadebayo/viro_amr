#include <memory>
#include "rclcpp/rclcpp.hpp"
#include "viro_nav_server/viro_nav_node.hpp"

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::NodeOptions options;
  auto node = std::make_shared<viro_nav::ViroNavNode>(options);
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
