#include <memory>
#include "rclcpp/rclcpp.hpp"
#include "viro_costmap_2d/viro_costmap_2d.hpp"

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<viro_nav::ViroCostMap2D>(rclcpp::NodeOptions());
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
