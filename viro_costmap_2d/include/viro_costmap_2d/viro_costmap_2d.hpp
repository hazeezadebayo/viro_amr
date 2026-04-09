
#ifndef VIRO_COSTMAP_2D__VIRO_COSTMAP_2D_HPP_
#define VIRO_COSTMAP_2D__VIRO_COSTMAP_2D_HPP_

struct Params
{
  struct ObstacleLayer
  {
    double inflation_radius;
    double obstacle_range;
  } obstacle_layer;
  struct InflationLayer
  {
    double inflation_radius;
  } inflation_layer;
  double publish_global_costmap_hz;
  bool rolling_window;
  double local_width;
  double local_height;
  double publish_local_costmap_hz;
};

#include <rclcpp/rclcpp.hpp>

#include "viro_nav_msgs/srv/get_cost_map2_d.hpp"
#include "viro_nav_msgs/srv/get_map.hpp"
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <std_srvs/srv/trigger.hpp>

#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

namespace viro_nav
{

class ViroCostMap2D : public rclcpp::Node
{
public:
  explicit ViroCostMap2D(const rclcpp::NodeOptions & options);

protected:
  void getParam();

  void initTf();
  void initPublisher();
  void initSubscription();
  void initServiceServer();
  void initServiceClient();
  void initTimer();

  void createCostMap2DLayers(const nav_msgs::msg::OccupancyGrid & map);
  nav_msgs::msg::OccupancyGrid createStaticLayer(const nav_msgs::msg::OccupancyGrid & map);
  nav_msgs::msg::OccupancyGrid createInflationLayer(const nav_msgs::msg::OccupancyGrid & map);
  void createObstacleLayer();
  void createLocalCostmap();

  void calculateInflation(
    nav_msgs::msg::OccupancyGrid & map, const double & inflation_radius, const uint32_t & map_x,
    const uint32_t & map_y);
  double calculateCost(double stochastic_variable, double inflation_radius);
  double normalizeCost(double max_cost, double cost);

  std::vector<std::pair<uint32_t, uint32_t>> calculateHitPoint(
    sensor_msgs::msg::LaserScan scan, geometry_msgs::msg::PoseStamped lidar_pose);
  geometry_msgs::msg::PoseStamped getMapFrameRobotPose();

  void getMap();

  void publishCostMap2DLayers(
    std::map<std::string, nav_msgs::msg::OccupancyGrid::UniquePtr> & costmap_2d_layers);

private:
  rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr static_layer_pub_;
  rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr inflation_layer_pub_;
  rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr obstacle_layer_pub_;
  rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr costmap_2d_pub_;
  rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr local_costmap_pub_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
  rclcpp::Service<viro_nav_msgs::srv::GetCostMap2D>::SharedPtr get_costmap_2d_srv_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr publish_map_srv_;
  rclcpp::Client<viro_nav_msgs::srv::GetMap>::SharedPtr get_map_srv_client_;

  rclcpp::TimerBase::SharedPtr create_obstacle_layer_timer_;
  rclcpp::TimerBase::SharedPtr create_local_costmap_timer_;
  rclcpp::TimerBase::SharedPtr init_timer_;

  Params params_;

  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;

  std::map<std::string, nav_msgs::msg::OccupancyGrid::UniquePtr> costmap_2d_layers_;

  nav_msgs::msg::OccupancyGrid map_;
  sensor_msgs::msg::LaserScan scan_;

  bool get_map_, get_scan_, get_lidar_pose_;

  std::string map_frame_, robot_frame_;
  double obstacle_layer_inflation_radius_, inflation_layer_inflation_radius_;
  double obstacle_layer_obstacle_range_;
  u_int32_t publish_costmap_2d_ms_;
};

}  // namespace viro_nav

#endif  // VIRO_COSTMAP_2D__VIRO_COSTMAP_2D_HPP_
