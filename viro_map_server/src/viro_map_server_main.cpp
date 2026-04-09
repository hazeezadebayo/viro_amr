#include <memory>
#include "rclcpp/rclcpp.hpp"
#include "viro_map_server/viro_map_server.hpp"

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<viro_nav::ViroMapServer>(rclcpp::NodeOptions());
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
