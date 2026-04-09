#include <memory>
#include "rclcpp/rclcpp.hpp"
#include "viro_planner/viro_planner_node.hpp"

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::NodeOptions options;
  auto node = std::make_shared<viro_nav::ViroPlannerNode>(options);
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
