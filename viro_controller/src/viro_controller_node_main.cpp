#include <memory>
#include "rclcpp/rclcpp.hpp"
#include "viro_controller/viro_controller_node.hpp"

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::NodeOptions options;
  auto node = std::make_shared<ViroControllerNode>(options);
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
