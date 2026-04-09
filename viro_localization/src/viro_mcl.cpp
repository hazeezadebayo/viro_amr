// SPDX-License-Identifier: GPL-3.0

#include "viro_localization/viro_mcl.hpp"
#include "viro_localization/mcl/particle.hpp"
#include "rclcpp_components/register_node_macro.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include <nav2_util/geometry_utils.hpp>
#include <nav2_util/string_utils.hpp>

#include <nav_msgs/msg/occupancy_grid.hpp>
#include <nav_msgs/srv/get_map.hpp>
#include <std_msgs/msg/float32.hpp>
#include <std_srvs/srv/trigger.hpp>

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>

#include <sensor_msgs/msg/laser_scan.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

#include <tf2/LinearMath/Transform.h>
#include <tf2/convert.h>
#include <tf2/time.h>
#include <tf2/utils.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/create_timer_ros.h>
#include <tf2_ros/message_filter.h>
#include <tf2_ros/transform_broadcaster.h>
#include <tf2_ros/transform_listener.h>

#include <visualization_msgs/msg/marker_array.hpp>
#include <nav2_msgs/msg/particle_cloud.hpp>


namespace viro_nav
{

namespace
{

/**
 * @brief Convert a yaw angle into a quaternion.
 *
 * This tiny helper makes the TF and ROS message code much easier to read.
 */
geometry_msgs::msg::Quaternion yawToQuaternion(double yaw)
{
  tf2::Quaternion q;
  q.setRPY(0.0, 0.0, yaw);
  return tf2::toMsg(q);
}

/**
 * @brief Build a Pose message from a particle.
 */
geometry_msgs::msg::Pose particleToPose(const mcl::Particle & particle)
{
  geometry_msgs::msg::Pose pose;
  pose.position.x = particle.pose.position.x;
  pose.position.y = particle.pose.position.y;
  pose.position.z = 0.0;
  pose.orientation = yawToQuaternion(particle.pose.euler.yaw);
  return pose;
}

/**
 * @brief Build a PoseStamped message from a particle.
 */
geometry_msgs::msg::PoseStamped particleToPoseStamped(
  const mcl::Particle & particle, const std::string & frame_id, const rclcpp::Time & stamp)
{
  geometry_msgs::msg::PoseStamped msg;
  msg.header.frame_id = frame_id;
  msg.header.stamp = stamp;
  msg.pose = particleToPose(particle);
  return msg;
}

}  // namespace

ViroMCL::ViroMCL(const rclcpp::NodeOptions & options)
: Node("viro_mcl_node", options),
  is_localized_(false),
  scan_receive_(false),
  map_receive_(false),
  map_receive_once_(false),
  init_tf_(false),
  init_mcl_(false),
  init_likelihood_map_(false),
  force_update_(false),
  accumulated_d_(0.0),
  accumulated_a_(0.0),
  accumulated_start_d_(0.0),
  accumulated_start_a_(0.0),
  divergence_count_(0)
{
  RCLCPP_INFO(this->get_logger(), "Starting ViroMCL.");

  getParam();
  initPubSub();
  initServiceServer();
  initServiceClient();

  // Async initialization to avoid blocking constructor (which can hang the executor)
  init_timer_ = create_wall_timer(
    std::chrono::milliseconds(100),
    [this]() {
      getMap();
      init_timer_->cancel();
    });
}

ViroMCL::~ViroMCL()
{
  RCLCPP_INFO(this->get_logger(), "Shutting down ViroMCL.");
}

void ViroMCL::getParam()
{
  RCLCPP_INFO(get_logger(), "Loading parameters.");

  this->declare_parameter("transform_tolerance", 0.1);
  this->declare_parameter("particle_size", 500);
  this->declare_parameter("initial_pose_x", 0.0);
  this->declare_parameter("initial_pose_y", 0.0);
  this->declare_parameter("initial_pose_a", 0.0);
  this->declare_parameter("loop_mcl_hz", 10.0);
  this->declare_parameter("map_frame", "map");
  this->declare_parameter("odom_frame", "odom");
  this->declare_parameter("robot_frame", "base_footprint");
  this->declare_parameter("alpha_trans_trans", 0.2);
  this->declare_parameter("alpha_trans_rotate", 0.2);
  this->declare_parameter("alpha_rotate_trans", 0.2);
  this->declare_parameter("alpha_rotate_rotate", 0.2);
  this->declare_parameter("update_min_d", 0.02);
  this->declare_parameter("update_min_a", 0.03);
  this->declare_parameter("likelihood_dist", 0.5);
  this->declare_parameter("publish_particles_scan_match_point", false);
  this->declare_parameter("lidar_x", -0.064);
  this->declare_parameter("lidar_y", 0.0);
  this->declare_parameter("lidar_yaw", 0.0);

  this->get_parameter("transform_tolerance", transform_tolerance_);
  this->get_parameter("particle_size", particle_size_);
  this->get_parameter("initial_pose_x", initial_pose_x_);
  this->get_parameter("initial_pose_y", initial_pose_y_);
  this->get_parameter("initial_pose_a", initial_pose_a_);
  this->get_parameter("loop_mcl_hz", loop_mcl_hz_);
  this->get_parameter("map_frame", map_frame_);
  this->get_parameter("odom_frame", odom_frame_);
  this->get_parameter("robot_frame", robot_frame_);
  this->get_parameter("alpha_rotate_rotate", alpha1_);
  this->get_parameter("alpha_rotate_trans", alpha2_);
  this->get_parameter("alpha_trans_trans", alpha3_);
  this->get_parameter("alpha_trans_rotate", alpha4_);
  this->get_parameter("update_min_d", update_min_d_);
  this->get_parameter("update_min_a", update_min_a_);
  this->get_parameter("likelihood_dist", likelihood_dist_);
  this->get_parameter("publish_particles_scan_match_point", publish_particles_scan_match_point_);
  this->get_parameter("lidar_x", lidar_x_);
  this->get_parameter("lidar_y", lidar_y_);
  this->get_parameter("lidar_yaw", lidar_yaw_);

  // Convert frequency into period.
  if (loop_mcl_hz_ <= 0.0) {
    loop_mcl_hz_ = 10.0;
  }

  this->declare_parameter("mcl_start_threshold_d", 0.01);
  this->declare_parameter("mcl_start_threshold_a", 0.01);
  this->declare_parameter("divergence_likelihood_threshold", 0.02);
  this->declare_parameter("max_divergence_count", 30);

  this->get_parameter("mcl_start_threshold_d", mcl_start_threshold_d_);
  this->get_parameter("mcl_start_threshold_a", mcl_start_threshold_a_);
  this->get_parameter("divergence_likelihood_threshold", divergence_likelihood_threshold_);
  this->get_parameter("max_divergence_count", max_divergence_count_);

  RCLCPP_INFO(get_logger(), "Parameters loaded.");
}

void ViroMCL::initPubSub()
{
  RCLCPP_INFO(get_logger(), "Creating publishers and subscribers.");

  particle_cloud_pub_ = create_publisher<nav2_msgs::msg::ParticleCloud>("particle_cloud", 2);

  likelihood_map_pub_ = create_publisher<nav_msgs::msg::OccupancyGrid>(
    "likelihood_map", rclcpp::QoS(rclcpp::KeepLast(1)).transient_local().reliable());

  particles_scan_match_point_publisher_ =
    create_publisher<visualization_msgs::msg::MarkerArray>("mcl_match", 2);

  marginal_likelihood_publisher_ =
    create_publisher<std_msgs::msg::Float32>("marginal_likelihood", 2);

  mcl_pose_publisher_ = create_publisher<geometry_msgs::msg::PoseStamped>("mcl_pose", 2);

  std::string scan_topic = this->declare_parameter<std::string>("scan_topic", "scan");
  std::string initialpose_topic = this->declare_parameter<std::string>("initialpose_topic", "initialpose");

  scan_sub_ = create_subscription<sensor_msgs::msg::LaserScan>(
    scan_topic, 1, std::bind(&ViroMCL::receiveScan, this, std::placeholders::_1));

  initial_pose_sub_ = create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(
    initialpose_topic, 1, std::bind(&ViroMCL::receiveInitialPose, this, std::placeholders::_1));

  RCLCPP_INFO(get_logger(), "Publishers and subscribers are ready.");
}

void ViroMCL::initServiceServer()
{
  auto publish_likelihoodfield_map =
    [this](
      const std::shared_ptr<rmw_request_id_t> request_header,
      [[maybe_unused]] const std::shared_ptr<std_srvs::srv::Trigger_Request> request,
      std::shared_ptr<std_srvs::srv::Trigger_Response> response) -> void {
    (void)request_header;

    if (init_likelihood_map_ && map_receive_ && mcl_) {
      // Build a visualization copy of the map and publish the likelihood field in it.
      nav_msgs::msg::OccupancyGrid likelihood_map = map_;
      mcl_->likelihood_field_->getLikelihoodField(likelihood_map.data);
      likelihood_map_pub_->publish(likelihood_map);

      response->success = true;
      response->message = "Likelihood field map published.";
    } else {
      response->success = false;
      response->message = "Likelihood field map is not ready yet.";
    }
  };

  publish_likelihoodfield_map_srv_ = create_service<std_srvs::srv::Trigger>(
    "publish_likelihoodfield_map", publish_likelihoodfield_map);
}

void ViroMCL::initServiceClient()
{
  get_map_srv_client_ = this->create_client<viro_nav_msgs::srv::GetMap>("/get_map");
}

void ViroMCL::getMap()
{
  RCLCPP_INFO(get_logger(), "Requesting map.");

  while (!get_map_srv_client_->wait_for_service(std::chrono::seconds(1))) {
    if (!rclcpp::ok()) {
      RCLCPP_ERROR(this->get_logger(), "Interrupted while waiting for get_map service.");
      return;
    }

    RCLCPP_INFO(this->get_logger(), "Waiting for get_map service...");
  }

  auto request = std::make_shared<viro_nav_msgs::srv::GetMap::Request>();

  using ServiceResponseFuture = rclcpp::Client<viro_nav_msgs::srv::GetMap>::SharedFuture;

  auto response_received_callback = [this](ServiceResponseFuture future) {
    std::lock_guard<std::recursive_mutex> lock(state_mutex_);
    const auto result = future.get();
    map_ = result.get()->map;
    map_receive_ = true;
    RCLCPP_INFO(get_logger(), "Map received.");
  };

  (void)get_map_srv_client_->async_send_request(request, response_received_callback);
}

void ViroMCL::receiveScan(const sensor_msgs::msg::LaserScan::SharedPtr msg)
{
  RCLCPP_INFO_ONCE(this->get_logger(), "First scan received in ViroMCL.");
  std::lock_guard<std::recursive_mutex> lock(state_mutex_);
  if (!init_tf_) {
    initTf();
  }
  scan_ = *msg;
  scan_receive_ = true;
  const rclcpp::Time stamp = msg->header.stamp;

  if (rclcpp::ok() && map_receive_ && init_tf_) {
    if (!init_mcl_) {
      initMcl();
      if (!getCurrentRobotPose(past_pose_, stamp)) {
        return;
      }
      init_mcl_ = true;
      return;
    }

    if (!getCurrentRobotPose(current_pose_, stamp)) {
      return;
    }

    mcl_->motion_model_->getDelta(
      delta_x_, delta_y_, delta_yaw_, current_pose_.pose.position.x, past_pose_.pose.position.x,
      current_pose_.pose.position.y, past_pose_.pose.position.y,
      tf2::getYaw(current_pose_.pose.orientation), tf2::getYaw(past_pose_.pose.orientation));

    const double d_dist = std::hypot(delta_x_, delta_y_);
    const double d_angle = std::abs(delta_yaw_);

    // 1. Prediction step: Apply to particles EVERY SCAN to prevent lag
    // We use a small hysteresis (1mm / 0.1deg) to avoid injecting noise from EKF jitter
    if (d_dist > 1e-3 || d_angle > 1e-3) {
      mcl_->motion_model_->update(
        mcl_->particles_, tf2::getYaw(past_pose_.pose.orientation), delta_x_, delta_y_,
        delta_yaw_);
    }

    // Accumulate movement for update triggering
    accumulated_d_ += d_dist;
    accumulated_a_ += d_angle;
    accumulated_start_d_ += d_dist;
    accumulated_start_a_ += d_angle;

    // 2. Start trigger: activation if cumulative motion detected
    if (!is_localized_) {
      if (accumulated_start_d_ > mcl_start_threshold_d_ || accumulated_start_a_ > mcl_start_threshold_a_) {
        is_localized_ = true;
        RCLCPP_INFO(get_logger(), "MCL Activated via cumulative motion detection!");
        force_update_ = true; // Force first update immediately
      }
    }

    // 4. Update and Resampling (Only if localized and threshold met)
    bool observation_updated = false;
    if (is_localized_ && (force_update_ || accumulated_d_ >= update_min_d_ || accumulated_a_ >= update_min_a_)) {
      mcl_->observation_model_->update(mcl_->particles_, scan_.ranges);

      const double neff = mcl_->resampling_->effectiveSampleSize(mcl_->particles_);
      if (neff < static_cast<double>(particle_size_) * 0.5) {
        mcl_->resampling_->resampling(mcl_->particles_);
      }
      observation_updated = true;
      accumulated_d_ = 0.0;
      accumulated_a_ = 0.0;
    }

    // 5. High-Frequency State Publication (Conditional on movement to reduce jitter)
    // We update the mean particle and TF only if we moved > 1cm or 0.1rad, 
    // or if a sensor update occurred, OR to force a periodic refresh.
    static rclcpp::Time last_tf_update = this->now();
    bool should_update_tf = force_update_ || observation_updated || (d_dist > 0.01) || (d_angle > 0.05) || 
                           ((this->now() - last_tf_update).seconds() > 0.5);

    if (init_mcl_ && should_update_tf) {
      mcl_->getMeanParticle(maximum_likelihood_particle_);
      transformMapToOdom(stamp);
      last_tf_update = this->now();
      force_update_ = false; 
    }

    past_pose_ = current_pose_;
    mcl_to_ros2(stamp);
  }
}

void ViroMCL::receiveInitialPose(
  const geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr msg)
{
  std::lock_guard<std::recursive_mutex> lock(state_mutex_);
  if (!init_tf_) {
    initTf();
  }
  const rclcpp::Time stamp = msg->header.stamp;
  RCLCPP_INFO(get_logger(), "Initial pose received.");

  if (!mcl_) {
    initial_pose_x_ = msg->pose.pose.position.x;
    initial_pose_y_ = msg->pose.pose.position.y;
    initial_pose_a_ = tf2::getYaw(msg->pose.pose.orientation);
    return;
  }

  mcl_->initParticles(
    msg->pose.pose.position.x, msg->pose.pose.position.y, tf2::getYaw(msg->pose.pose.orientation),
    particle_size_);

  is_localized_ = true;
  force_update_ = true;
  
  // Use current time for the snap broadcast to ensure TF accepts it
  const rclcpp::Time now = this->now();
  mcl_->getMeanParticle(maximum_likelihood_particle_);
  transformMapToOdom(now);
  mcl_to_ros2(now);

  if (!getCurrentRobotPose(past_pose_, now)) {
    RCLCPP_WARN(get_logger(), "Initial pose received but cannot get transform to odom!");
  }

  RCLCPP_INFO(get_logger(), "Particle set reinitialized from initial pose. MCL Activated!");
}

void ViroMCL::initTf()
{
  RCLCPP_INFO(get_logger(), "Initializing TF.");

  tf_broadcaster_.reset();
  tf_listener_.reset();
  tf_buffer_.reset();

  tf_buffer_ = std::make_shared<tf2_ros::Buffer>(get_clock());
  tf_buffer_->setUsingDedicatedThread(true);
  tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_, shared_from_this(), false);
  tf_broadcaster_ = std::make_shared<tf2_ros::TransformBroadcaster>(shared_from_this());

  latest_tf_ = tf2::Transform::getIdentity();
  init_tf_ = true;

  RCLCPP_INFO(get_logger(), "TF ready.");
}

void ViroMCL::transformMapToOdom(const rclcpp::Time & stamp)
{
  std::lock_guard<std::recursive_mutex> lock(state_mutex_);
  try {
    tf2::Quaternion q_mcl;
    q_mcl.setRPY(0.0, 0.0, maximum_likelihood_particle_.pose.euler.yaw);
    tf2::Transform map_to_base(
      q_mcl, tf2::Vector3(
               maximum_likelihood_particle_.pose.position.x,
               maximum_likelihood_particle_.pose.position.y, 0.0));

    geometry_msgs::msg::TransformStamped odom_to_base_msg;
    try {
      odom_to_base_msg = tf_buffer_->lookupTransform(odom_frame_, robot_frame_, stamp, tf2::durationFromSec(0.0));
    } catch (tf2::TransformException & ex) {
      // Fallback to latest available transform if specific stamp fails (robustness against sim jitter)
      odom_to_base_msg = tf_buffer_->lookupTransform(odom_frame_, robot_frame_, tf2::TimePointZero);
      RCLCPP_DEBUG(get_logger(), "Exact TF lookup failed, used latest: %s", ex.what());
    }

    tf2::Transform odom_to_base;
    tf2::fromMsg(odom_to_base_msg.transform, odom_to_base);

    latest_tf_ = map_to_base * odom_to_base.inverse();
  } catch (tf2::TransformException & ex) {
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, 
                         "Could not calculate map to odom tf: %s", ex.what());
  }
}

void ViroMCL::publishLatestTf(const rclcpp::Time & stamp)
{
  geometry_msgs::msg::TransformStamped mcl_tf;
  mcl_tf.header.stamp = stamp + tf2::durationFromSec(transform_tolerance_);
  mcl_tf.header.frame_id = map_frame_;
  mcl_tf.child_frame_id = odom_frame_;
  mcl_tf.transform = tf2::toMsg(latest_tf_);

  tf_broadcaster_->sendTransform(mcl_tf);
}

bool ViroMCL::getCurrentRobotPose(
  geometry_msgs::msg::PoseStamped & current_pose, const rclcpp::Time & stamp)
{
  if (!tf_buffer_->canTransform(odom_frame_, robot_frame_, stamp, tf2::durationFromSec(0.0))) {
    // Check if latest is available at least
    if (!tf_buffer_->canTransform(odom_frame_, robot_frame_, tf2::TimePointZero)) {
      RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 5000,
                   "MCL cannot find any transform from %s to %s. Available frames: %s", 
                   odom_frame_.c_str(), robot_frame_.c_str(), tf_buffer_->allFramesAsString().c_str());
      return false;
    }
  }

  geometry_msgs::msg::PoseStamped robot_pose;
  tf2::toMsg(tf2::Transform::getIdentity(), robot_pose.pose);
  robot_pose.header.frame_id = robot_frame_;
  robot_pose.header.stamp = stamp;

  try {
    if (tf_buffer_->canTransform(odom_frame_, robot_frame_, stamp)) {
      tf_buffer_->transform(robot_pose, current_pose, odom_frame_);
    } else {
      // Fallback to latest
      geometry_msgs::msg::TransformStamped latest_transform = 
        tf_buffer_->lookupTransform(odom_frame_, robot_frame_, tf2::TimePointZero);
      tf2::doTransform(robot_pose, current_pose, latest_transform);
    }
  } catch (tf2::TransformException & ex) {
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "TF transformation failed: %s", ex.what());
    return false;
  }
  return true;
}

void ViroMCL::setParticles(nav2_msgs::msg::ParticleCloud & particles, const rclcpp::Time & stamp)
{
  std_msgs::msg::Header header;
  header.frame_id = map_frame_;
  header.stamp = stamp;
  particles.set__header(header);

  particles.particles.resize(mcl_->particles_.size());

  for (std::size_t i = 0; i < mcl_->particles_.size(); ++i) {
    particles.particles[i].pose = particleToPose(mcl_->particles_[i]);
    particles.particles[i].weight = mcl_->particles_[i].weight;
  }
}

geometry_msgs::msg::PoseStamped ViroMCL::getMclPose(const mcl::Particle particle, const rclcpp::Time & stamp)
{
  return particleToPoseStamped(particle, map_frame_, stamp);
}

visualization_msgs::msg::MarkerArray ViroMCL::createSphereMarkerArray(
  const std::vector<std::vector<double>> particles_scan_match_point)
{
  visualization_msgs::msg::MarkerArray marker_array;

  std_msgs::msg::Header header;
  header.frame_id = map_frame_;
  header.stamp = ros_clock_.now();

  int id = 0;

  for (const auto & hit_xy : particles_scan_match_point) {
    if (hit_xy.size() < 2) {
      continue;
    }

    visualization_msgs::msg::Marker marker;
    marker.set__header(header);
    marker.ns = "mcl_match";
    marker.id = id++;
    marker.type = visualization_msgs::msg::Marker::SPHERE;
    marker.action = visualization_msgs::msg::Marker::ADD;

    marker.scale.x = 0.1;
    marker.scale.y = 0.1;
    marker.scale.z = 0.1;

    marker.color.a = 1.0;
    marker.color.r = 1.0;
    marker.color.g = 0.0;
    marker.color.b = 0.0;

    marker.pose.position.x = hit_xy[0];
    marker.pose.position.y = hit_xy[1];
    marker.pose.position.z = 0.2;

    marker_array.markers.push_back(marker);
  }

  return marker_array;
}

void ViroMCL::initMcl()
{
  // Note: state_mutex_ should already be held by caller (receiveScan or receiveInitialPose)
  if (!map_receive_ || !scan_receive_) {
    return;
  }

  RCLCPP_INFO(get_logger(), "Initializing MCL. Map: %dx%d, Res: %f, Lidar: (%f, %f, %f)",
    map_.info.width, map_.info.height, map_.info.resolution, lidar_x_, lidar_y_, lidar_yaw_);

  mcl_.reset();
  mcl_ = std::make_shared<mcl::Mcl>(
    initial_pose_x_, initial_pose_y_, initial_pose_a_, alpha1_, alpha2_, alpha3_, alpha4_,
    particle_size_, likelihood_dist_, map_.info.width, map_.info.height, map_.info.resolution,
    map_.info.origin.position.x, map_.info.origin.position.y, map_.data, scan_.angle_min,
    scan_.angle_max, scan_.angle_increment, scan_.range_min, scan_.range_max,
    publish_particles_scan_match_point_);

  // Update lidar offset in observation model.
  if (mcl_ && mcl_->observation_model_) {
    mcl_->observation_model_->lidar_x_ = lidar_x_;
    mcl_->observation_model_->lidar_y_ = lidar_y_;
    mcl_->observation_model_->lidar_yaw_ = lidar_yaw_;
  }

  // Publish a visualization map that actually contains the likelihood field.
  nav_msgs::msg::OccupancyGrid likelihood_map = map_;
  mcl_->likelihood_field_->getLikelihoodField(likelihood_map.data);
  likelihood_map_pub_->publish(likelihood_map);

  mcl_->initParticles(initial_pose_x_, initial_pose_y_, initial_pose_a_, particle_size_);

  init_mcl_ = true;
  init_likelihood_map_ = true;

  RCLCPP_INFO(get_logger(), "MCL ready.");
}

void ViroMCL::publishParticles(const nav2_msgs::msg::ParticleCloud & particles)
{
  particle_cloud_pub_->publish(particles);
}

void ViroMCL::publishMclPose(const geometry_msgs::msg::PoseStamped & pose)
{
  mcl_pose_publisher_->publish(pose);
}

void ViroMCL::publishMarginalLikelihood(float likelihood)
{
  std_msgs::msg::Float32 msg;
  msg.data = likelihood;
  marginal_likelihood_publisher_->publish(msg);
}

void ViroMCL::publishParticlesScanMatchPoint(
  const visualization_msgs::msg::MarkerArray & marker_array)
{
  particles_scan_match_point_publisher_->publish(marker_array);
}

void ViroMCL::mcl_to_ros2(const rclcpp::Time & stamp)
{
  std::lock_guard<std::recursive_mutex> lock(state_mutex_);
  nav2_msgs::msg::ParticleCloud particles;

  setParticles(particles, stamp);
  publishParticles(particles);
  publishMclPose(getMclPose(maximum_likelihood_particle_, stamp));
  publishMarginalLikelihood(static_cast<float>(mcl_->getMarginalLikelihood()));
  publishLatestTf(stamp);

  if (publish_particles_scan_match_point_) {
    publishParticlesScanMatchPoint(createSphereMarkerArray(mcl_->getParticlesScanMatchPoint()));
  }
}


}  // namespace viro_nav


RCLCPP_COMPONENTS_REGISTER_NODE(viro_nav::ViroMCL)