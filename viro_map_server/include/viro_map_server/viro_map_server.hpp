
#ifndef VIRO_MAP_SERVER__VIRO_MAP_SERVER_HPP_
#define VIRO_MAP_SERVER__VIRO_MAP_SERVER_HPP_


#include <rclcpp/rclcpp.hpp>

#include "viro_nav_msgs/srv/get_map.hpp"
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <std_srvs/srv/trigger.hpp>

namespace viro_nav
{

struct Pgm
{
  std::string header, image;
  int rows, cols, max_val, negate;
  double resolution, occupied_thresh, free_thresh;
  std::vector<unsigned char> pixels;
  std::vector<double> origin;
};

class ViroMapServer : public rclcpp::Node
{
public:
  explicit ViroMapServer(const rclcpp::NodeOptions & options);

protected:
  void getParam();

  void initPublisher();
  void initService();

  bool readMapYaml(Pgm & pgm);
  bool readPgm(Pgm & pgm);
  void createOccupancyGrid(Pgm & pgm, nav_msgs::msg::OccupancyGrid & occupancy_grid);
  void publishMap(nav_msgs::msg::OccupancyGrid & occupancy_grid);

private:
  rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr map_pub_;
  rclcpp::TimerBase::SharedPtr map_pub_timer_;
  rclcpp::Service<viro_nav_msgs::srv::GetMap>::SharedPtr get_map_srv_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr publish_map_srv_;

  nav_msgs::msg::OccupancyGrid map_;
  std::string map_yaml_path_;
};

}  // namespace viro_nav

#endif  // VIRO_MAP_SERVER__VIRO_MAP_SERVER_HPP_
