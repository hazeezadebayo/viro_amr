// SPDX-License-Identifier: GPL-3.0

#ifndef VIRO_LOCALIZATION__VIRO_MCL_HPP_
#define VIRO_LOCALIZATION__VIRO_MCL_HPP_

/**
 * @file viro_localization.hpp
 * @brief Main ROS2 node that connects MCL with the real robot system.
 *
 * This class is intentionally designed to:
 *  - Be EASY to read for students
 *  - Be EASY to extend (e.g. add VIO later)
 *  - Keep MCL independent from ROS
 */

#include "viro_localization/mcl/mcl.hpp"

#include <rclcpp/rclcpp.hpp>
#include <mutex>

// ROS messages
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <nav2_msgs/msg/particle_cloud.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <std_msgs/msg/float32.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <visualization_msgs/msg/marker_array.hpp>

// TF (coordinate transformations)
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_broadcaster.h>
#include <tf2_ros/transform_listener.h>

// Service
#include "viro_nav_msgs/srv/get_map.hpp"

#include <memory>
#include <string>
#include <vector>

namespace viro_nav
{

/**
 * @brief Motion increment used by MCL
 *
 * This structure represents how the robot moved between two time steps.
 *
 * It is VERY IMPORTANT because:
 *  - It decouples motion source (odom, VIO, etc.) from MCL
 *  - Makes the system modular and reusable
 */
struct MotionDelta
{
  double dx;    ///< translation in x direction (meters)
  double dy;    ///< translation in y direction (meters)
  double dyaw;  ///< rotation (radians)
};

/**
 * @class ViroMCL
 * @brief Main ROS2 node handling localization using MCL.
 *
 * Responsibilities:
 *  1. Receive sensor data (laser scan, map)
 *  2. Compute motion (odometry now, VIO later)
 *  3. Run MCL algorithm
 *  4. Publish results
 *
 * Important design principle:
 *  👉 MCL itself does NOT depend on ROS.
 *  👉 This class is only a bridge between ROS and MCL.
 */
class ViroMCL : public rclcpp::Node
{
public:
  explicit ViroMCL(const rclcpp::NodeOptions & options);
  ~ViroMCL();

protected:
  void getParam();
  void initPubSub();
  void initServiceServer();
  void initServiceClient();

  void receiveScan(const sensor_msgs::msg::LaserScan::SharedPtr msg);
  void receiveInitialPose(const geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr msg);

  void transformMapToOdom(const rclcpp::Time & stamp);
  void initTf();
  bool getCurrentRobotPose(geometry_msgs::msg::PoseStamped & current_pose, const rclcpp::Time & stamp);

  void setParticles(nav2_msgs::msg::ParticleCloud & particles, const rclcpp::Time & stamp);
  geometry_msgs::msg::PoseStamped getMclPose(const mcl::Particle particle, const rclcpp::Time & stamp);

  visualization_msgs::msg::MarkerArray createSphereMarkerArray(
    const std::vector<std::vector<double>> particles_scan_match_point);

  void initMcl();

  void publishParticles(const nav2_msgs::msg::ParticleCloud & particles);
  void publishMclPose(const geometry_msgs::msg::PoseStamped & pose);
  void publishMarginalLikelihood(float likelihood);
  void publishParticlesScanMatchPoint(const visualization_msgs::msg::MarkerArray & marker_array);

  void mcl_to_ros2(const rclcpp::Time & stamp);
  void publishLatestTf(const rclcpp::Time & stamp);

  void getMap();

private:
  rclcpp::Clock ros_clock_;

  rclcpp::Publisher<nav2_msgs::msg::ParticleCloud>::SharedPtr particle_cloud_pub_;
  rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr likelihood_map_pub_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr mcl_pose_publisher_;
  rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr marginal_likelihood_publisher_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr
    particles_scan_match_point_publisher_;

  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr initial_pose_sub_;

  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr publish_likelihoodfield_map_srv_;
  rclcpp::Client<viro_nav_msgs::srv::GetMap>::SharedPtr get_map_srv_client_;


  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  std::shared_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;

  std::shared_ptr<mcl::Mcl> mcl_;

  nav_msgs::msg::OccupancyGrid map_;
  sensor_msgs::msg::LaserScan scan_;

  geometry_msgs::msg::PoseStamped current_pose_, past_pose_;
  double delta_x_, delta_y_, delta_yaw_;

  mcl::Particle maximum_likelihood_particle_;

  tf2::Transform latest_tf_;

  bool is_localized_, scan_receive_, map_receive_, map_receive_once_, init_tf_, init_mcl_, init_likelihood_map_;
  bool force_update_;
  double accumulated_d_, accumulated_a_;
  double accumulated_start_d_, accumulated_start_a_;

  rclcpp::TimerBase::SharedPtr init_timer_;

  // Divergence and Activation state
  int divergence_count_;

  // Parameters
  double transform_tolerance_;
  int particle_size_;
  double initial_pose_x_;
  double initial_pose_y_;
  double initial_pose_a_;
  double loop_mcl_hz_;
  std::string map_frame_;
  std::string odom_frame_;
  std::string robot_frame_;
  double alpha1_;
  double alpha2_;
  double alpha3_;
  double alpha4_;
  double update_min_d_;
  double update_min_a_;
  double likelihood_dist_;
  bool publish_particles_scan_match_point_;
  double lidar_x_;
  double lidar_y_;
  double lidar_yaw_;

  // New behavioral parameters
  double mcl_start_threshold_d_;
  double mcl_start_threshold_a_;
  double divergence_likelihood_threshold_;
  int max_divergence_count_;
  
  mutable std::recursive_mutex state_mutex_;
};

}  // namespace viro_nav

#endif  // VIRO_LOCALIZATION__VIRO_MCL_HPP_