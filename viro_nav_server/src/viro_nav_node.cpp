
#include "viro_nav_server/viro_nav_node.hpp"

#include <nav2_util/geometry_utils.hpp>

#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <tf2/utils.h>
#include <nav2_util/robot_utils.hpp>

#include <algorithm>
#include <cmath>
#include <condition_variable>
#include <functional>
#include <limits>

namespace viro_nav
{

double ViroNavNode::poseYaw(const geometry_msgs::msg::PoseStamped & pose) const
{
  return tf2::getYaw(pose.pose.orientation);
}

namespace
{

/**
 * @brief Build a zero twist command.
 */
geometry_msgs::msg::Twist makeZeroTwist()
{
  return geometry_msgs::msg::Twist();
}

}  // namespace

ViroNavNode::ViroNavNode(const rclcpp::NodeOptions & options)
: Node("viro_nav_node", options)
{
  getParam();
  initTf();
  initPublisher();
  initSubscription();
  initServiceClient();
  initActionServer();
  initTimer();
}

ViroNavNode::~ViroNavNode()
{
  publishStop();
  endExclusiveMotion();
}

void ViroNavNode::getParam()
{
  this->declare_parameter("viro_nav_server_loop_hz", 10.0);
  this->declare_parameter("goal_tolerance_xy", 0.25);
  this->declare_parameter("goal_tolerance_yaw", 0.35);
  this->declare_parameter("publish_stop_velocity_hz", 10.0);

  this->get_parameter("viro_nav_server_loop_hz", params_.viro_nav_server_loop_hz);
  this->get_parameter("goal_tolerance_xy", params_.goal_tolerance_xy);
  this->get_parameter("goal_tolerance_yaw", params_.goal_tolerance_yaw);
  this->get_parameter("publish_stop_velocity_hz", params_.publish_stop_velocity_hz);

  viro_nav_server_loop_hz_ =
    (params_.viro_nav_server_loop_hz > 0.0) ? params_.viro_nav_server_loop_hz : 10.0;
  goal_tolerance_xy_ = (params_.goal_tolerance_xy > 0.0) ? params_.goal_tolerance_xy : 0.25;
  goal_tolerance_yaw_ = (params_.goal_tolerance_yaw > 0.0) ? params_.goal_tolerance_yaw : 0.35;

  publish_stop_velocity_ms_ = 1.0 / std::max(params_.publish_stop_velocity_hz, 0.1) * 1000.0;
  
  this->declare_parameter("map_frame", "map");
  this->declare_parameter("odom_frame", "odom");
  this->declare_parameter("robot_frame", "base_footprint");

  map_frame_ = this->get_parameter("map_frame").as_string();
  odom_frame_ = this->get_parameter("odom_frame").as_string();
  robot_frame_ = this->get_parameter("robot_frame").as_string();

  // Sensible default speeds for the custom motion actions.
  default_linear_speed_ = 0.20;
  default_angular_speed_ = 0.70;
  teleop_timeout_sec_ = 10.0;
  waypoint_dwell_time_sec_ = 0.0;
  control_retry_sleep_ms_ = 50.0;
}

void ViroNavNode::initTf()
{
  tf_buffer_.reset();
  tf_buffer_ = std::make_shared<tf2_ros::Buffer>(get_clock());
  tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);
}

void ViroNavNode::initPublisher()
{
  cmd_vel_pub_ =
    create_publisher<geometry_msgs::msg::Twist>("cmd_vel", rclcpp::QoS(1).reliable());
}

void ViroNavNode::initSubscription()
{
  teleop_command_sub_ = create_subscription<std_msgs::msg::String>(
    "teleop_command", rclcpp::QoS(10),
    [this](const std_msgs::msg::String::SharedPtr msg) { setLatestTeleopCommand(msg->data); });
}

void ViroNavNode::initServiceClient()
{
  get_path_client_ = create_client<viro_nav_msgs::srv::GetPath>("get_path");
  get_twist_client_ = create_client<viro_nav_msgs::srv::GetTwist>("get_twist");
}

void ViroNavNode::initActionServer()
{
  using namespace std::placeholders;

  navigate_to_goal_action_server_ = rclcpp_action::create_server<NavigateToGoal>(
    get_node_base_interface(), get_node_clock_interface(), get_node_logging_interface(),
    get_node_waitables_interface(), "navigate_to_goal",
    std::bind(&ViroNavNode::handleNavigateToGoalGoal, this, _1, _2),
    std::bind(&ViroNavNode::handleNavigateToGoalCancel, this, _1),
    std::bind(&ViroNavNode::handleNavigateToGoalAccepted, this, _1));

  navigate_through_poses_action_server_ = rclcpp_action::create_server<NavigateThroughPoses>(
    get_node_base_interface(), get_node_clock_interface(), get_node_logging_interface(),
    get_node_waitables_interface(), "navigate_through_poses",
    std::bind(&ViroNavNode::handleNavigateThroughPosesGoal, this, _1, _2),
    std::bind(&ViroNavNode::handleNavigateThroughPosesCancel, this, _1),
    std::bind(&ViroNavNode::handleNavigateThroughPosesAccepted, this, _1));

  spin_action_server_ = rclcpp_action::create_server<Spin>(
    get_node_base_interface(), get_node_clock_interface(), get_node_logging_interface(),
    get_node_waitables_interface(), "spin",
    std::bind(&ViroNavNode::handleSpinGoal, this, _1, _2),
    std::bind(&ViroNavNode::handleSpinCancel, this, _1),
    std::bind(&ViroNavNode::handleSpinAccepted, this, _1));

  backup_action_server_ = rclcpp_action::create_server<Backup>(
    get_node_base_interface(), get_node_clock_interface(), get_node_logging_interface(),
    get_node_waitables_interface(), "backup",
    std::bind(&ViroNavNode::handleBackupGoal, this, _1, _2),
    std::bind(&ViroNavNode::handleBackupCancel, this, _1),
    std::bind(&ViroNavNode::handleBackupAccepted, this, _1));

  teleop_action_server_ = rclcpp_action::create_server<Teleop>(
    get_node_base_interface(), get_node_clock_interface(), get_node_logging_interface(),
    get_node_waitables_interface(), "teleop",
    std::bind(&ViroNavNode::handleTeleopGoal, this, _1, _2),
    std::bind(&ViroNavNode::handleTeleopCancel, this, _1),
    std::bind(&ViroNavNode::handleTeleopAccepted, this, _1));

  waypoint_follower_action_server_ = rclcpp_action::create_server<WaypointFollower>(
    get_node_base_interface(), get_node_clock_interface(), get_node_logging_interface(),
    get_node_waitables_interface(), "waypoint_follower",
    std::bind(&ViroNavNode::handleWaypointFollowerGoal, this, _1, _2),
    std::bind(&ViroNavNode::handleWaypointFollowerCancel, this, _1),
    std::bind(&ViroNavNode::handleWaypointFollowerAccepted, this, _1));

  compute_path_to_pose_action_server_ = rclcpp_action::create_server<ComputePathToPose>(
    get_node_base_interface(), get_node_clock_interface(), get_node_logging_interface(),
    get_node_waitables_interface(), "compute_path_to_pose",
    std::bind(&ViroNavNode::handleComputePathToPoseGoal, this, _1, _2),
    std::bind(&ViroNavNode::handleComputePathToPoseCancel, this, _1),
    std::bind(&ViroNavNode::handleComputePathToPoseAccepted, this, _1));

  navigate_to_pose_action_server_ = rclcpp_action::create_server<NavigateToPose>(
    get_node_base_interface(), get_node_clock_interface(), get_node_logging_interface(),
    get_node_waitables_interface(), "navigate_to_pose",
    std::bind(&ViroNavNode::handleNavigateToPoseGoal, this, _1, _2),
    std::bind(&ViroNavNode::handleNavigateToPoseCancel, this, _1),
    std::bind(&ViroNavNode::handleNavigateToPoseAccepted, this, _1));
}

void ViroNavNode::initTimer()
{
  stop_velocity_publish_timer_ = create_wall_timer(
    std::chrono::milliseconds{static_cast<int>(std::max(1.0, publish_stop_velocity_ms_))}, [this]() {
      if (!isMotionBusy()) {
        cmd_vel_pub_->publish(zero_twist_);
      }
    });
}

bool ViroNavNode::getMapFrameRobotPose(geometry_msgs::msg::PoseStamped & map_frame_robot_pose)
{
  geometry_msgs::msg::PoseStamped pose;
  try {
    // Try looking up the transform at the current time
    geometry_msgs::msg::TransformStamped transform = 
      tf_buffer_->lookupTransform(map_frame_, robot_frame_, tf2::TimePointZero);
    
    pose.header = transform.header;
    pose.pose.position.x = transform.transform.translation.x;
    pose.pose.position.y = transform.transform.translation.y;
    pose.pose.position.z = transform.transform.translation.z;
    pose.pose.orientation = transform.transform.rotation;
  } catch (const tf2::TransformException & ex) {
    // This handles Extrapolation, Connectivity, and Lookup errors in one place
    return false;
  }

  map_frame_robot_pose = pose;
  return true;
}

bool ViroNavNode::requestPath(
  const geometry_msgs::msg::PoseStamped & start, const geometry_msgs::msg::PoseStamped & goal,
  nav_msgs::msg::Path & path, const std::function<bool()> & cancel_checker)
{
  using namespace std::chrono_literals;

  if (!get_path_client_) {
    return false;
  }

  while (!get_path_client_->wait_for_service(1s)) {
    if (!rclcpp::ok()) {
      return false;
    }
    // If we have a cancel checker and it returns true, stop waiting.
    if (cancel_checker && cancel_checker()) {
      return false;
    }
  }

  auto request = std::make_shared<viro_nav_msgs::srv::GetPath::Request>();
  request->start = start;
  request->goal = goal;

  std::mutex mutex;
  std::condition_variable cv;
  bool done = false;
  bool success = false;

  using ServiceResponseFuture = rclcpp::Client<viro_nav_msgs::srv::GetPath>::SharedFuture;
  auto callback = [&](ServiceResponseFuture future) {
    std::lock_guard<std::mutex> lock(mutex);
    try {
      path = future.get()->path;
      success = true;
    } catch (...) {
      success = false;
    }
    done = true;
    cv.notify_one();
  };

  (void)get_path_client_->async_send_request(request, callback);

  std::unique_lock<std::mutex> lock(mutex);
  while (!done && rclcpp::ok()) {
    if (cancel_checker && cancel_checker()) {
      return false;
    }
    cv.wait_for(lock, std::chrono::milliseconds(50));
  }

  return done && success;
}

bool ViroNavNode::requestTwist(
  const geometry_msgs::msg::PoseStamped & robot_pose, const nav_msgs::msg::Path & path,
  geometry_msgs::msg::Twist & twist, const std::function<bool()> & cancel_checker)
{
  using namespace std::chrono_literals;

  if (!get_twist_client_) {
    return false;
  }

  while (!get_twist_client_->wait_for_service(1s)) {
    if (!rclcpp::ok()) {
      return false;
    }
    // If we have a cancel checker and it returns true, stop waiting.
    if (cancel_checker && cancel_checker()) {
      return false;
    }
  }

  auto request = std::make_shared<viro_nav_msgs::srv::GetTwist::Request>();
  request->robot_pose = robot_pose;
  request->path = path;

  std::mutex mutex;
  std::condition_variable cv;
  bool done = false;
  bool success = false;

  using ServiceResponseFuture = rclcpp::Client<viro_nav_msgs::srv::GetTwist>::SharedFuture;
  auto callback = [&](ServiceResponseFuture future) {
    std::lock_guard<std::mutex> lock(mutex);
    try {
      twist = future.get()->twist.twist;
      success = true;
    } catch (...) {
      success = false;
    }
    done = true;
    cv.notify_one();
  };

  (void)get_twist_client_->async_send_request(request, callback);

  std::unique_lock<std::mutex> lock(mutex);
  while (!done && rclcpp::ok()) {
    if (cancel_checker && cancel_checker()) {
      return false;
    }
    cv.wait_for(lock, std::chrono::milliseconds(50));
  }

  return done && success;
}

void ViroNavNode::publishStop()
{
  zero_twist_ = makeZeroTwist();
  cmd_vel_pub_->publish(zero_twist_);
}

double ViroNavNode::normalizeAngle(double yaw)
{
  return std::atan2(std::sin(yaw), std::cos(yaw));
}

double ViroNavNode::angularDistance(double from_yaw, double to_yaw) const
{
  return std::fabs(normalizeAngle(to_yaw - from_yaw));
}

double ViroNavNode::planarDistance(
  const geometry_msgs::msg::PoseStamped & a, const geometry_msgs::msg::PoseStamped & b) const
{
  return std::hypot(a.pose.position.x - b.pose.position.x, a.pose.position.y - b.pose.position.y);
}

bool ViroNavNode::isGoalReached(
  const geometry_msgs::msg::PoseStamped & current_pose, const geometry_msgs::msg::PoseStamped & goal_pose,
  float & distance_remaining) const
{
  distance_remaining = static_cast<float>(planarDistance(current_pose, goal_pose));
  
  const double current_yaw = poseYaw(current_pose);
  const double goal_yaw = poseYaw(goal_pose);
  const double yaw_error = std::abs(angularDistance(current_yaw, goal_yaw));

  return (distance_remaining < goal_tolerance_xy_) && (yaw_error < goal_tolerance_yaw_);
}

bool ViroNavNode::followPoseSequence(
  const std::vector<geometry_msgs::msg::PoseStamped> & poses, bool stop_at_each_pose,
  double dwell_time_sec, const std::function<bool()> & cancel_checker)
{
  for (const auto & pose : poses) {
    float distance_remaining = 0.0F;
    const bool reached = followPose(
      pose, distance_remaining, cancel_checker,
      [&](float, bool) {});

    if (!reached) {
      return false;
    }

    if (stop_at_each_pose && dwell_time_sec > 0.0) {
      publishStop();
      rclcpp::sleep_for(std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::duration<double>(dwell_time_sec)));
    }
  }

  return true;
}

bool ViroNavNode::performSpin(
  double target_angle, double angular_speed, const std::function<bool()> & cancel_checker)
{
  geometry_msgs::msg::PoseStamped start_pose;
  if (!getMapFrameRobotPose(start_pose)) {
    return false;
  }

  const double desired_angle = std::fabs(target_angle);
  const double command_speed = (angular_speed == 0.0) ? default_angular_speed_ : std::fabs(angular_speed);
  const double start_yaw = poseYaw(start_pose);

  rclcpp::Rate rate(std::max(1.0, viro_nav_server_loop_hz_));

  while (rclcpp::ok()) {
    if (cancel_checker()) {
      publishStop();
      return false;
    }

    geometry_msgs::msg::PoseStamped current_pose;
    if (!getMapFrameRobotPose(current_pose)) {
      publishStop();
      rate.sleep();
      continue;
    }

    const double rotated = angularDistance(start_yaw, poseYaw(current_pose));
    if (rotated >= desired_angle) {
      publishStop();
      return true;
    }

    geometry_msgs::msg::Twist twist;
    twist.angular.z = command_speed;
    cmd_vel_pub_->publish(twist);

    rate.sleep();
  }

  publishStop();
  return false;
}

bool ViroNavNode::performBackup(
  double target_distance, double speed, const std::function<bool()> & cancel_checker)
{
  geometry_msgs::msg::PoseStamped start_pose;
  if (!getMapFrameRobotPose(start_pose)) {
    return false;
  }

  const double desired_distance = std::fabs(target_distance);
  const double command_speed = (speed == 0.0) ? default_linear_speed_ : std::fabs(speed);

  rclcpp::Rate rate(std::max(1.0, viro_nav_server_loop_hz_));

  while (rclcpp::ok()) {
    if (cancel_checker()) {
      publishStop();
      return false;
    }

    geometry_msgs::msg::PoseStamped current_pose;
    if (!getMapFrameRobotPose(current_pose)) {
      publishStop();
      rate.sleep();
      continue;
    }

    const double traveled = planarDistance(start_pose, current_pose);
    if (traveled >= desired_distance) {
      publishStop();
      return true;
    }

    geometry_msgs::msg::Twist twist;
    twist.linear.x = -command_speed;
    cmd_vel_pub_->publish(twist);

    rate.sleep();
  }

  publishStop();
  return false;
}

geometry_msgs::msg::Twist ViroNavNode::teleopCommandToTwist(
  const std::string & command, double linear_speed, double angular_speed) const
{
  geometry_msgs::msg::Twist twist;

  if (command == "forward") {
    twist.linear.x = std::fabs(linear_speed);
  } else if (command == "backward") {
    twist.linear.x = -std::fabs(linear_speed);
  } else if (command == "left") {
    twist.angular.z = std::fabs(angular_speed);
  } else if (command == "right") {
    twist.angular.z = -std::fabs(angular_speed);
  } else {
    twist = geometry_msgs::msg::Twist();
  }

  return twist;
}

bool ViroNavNode::performTeleop(
  double duration_sec, double linear_speed, double angular_speed,
  const std::function<bool()> & cancel_checker)
{
  const double safe_duration = std::max(0.0, duration_sec);
  const auto start_time = now();
  rclcpp::Rate rate(std::max(10.0, viro_nav_server_loop_hz_));

  {
    std::lock_guard<std::mutex> lock(motion_mutex_);
    teleop_enabled_ = true;
  }

  while (rclcpp::ok()) {
    if (cancel_checker()) {
      publishStop();
      return false;
    }

    const double elapsed = (now() - start_time).seconds();
    if (elapsed >= safe_duration) {
      publishStop();
      return true;
    }

    const std::string command = latestTeleopCommand();
    const geometry_msgs::msg::Twist twist = teleopCommandToTwist(command, linear_speed, angular_speed);
    cmd_vel_pub_->publish(twist);

    rate.sleep();
  }

  publishStop();
  return false;
}

bool ViroNavNode::beginExclusiveMotion(const std::string & name)
{
  std::lock_guard<std::mutex> lock(motion_mutex_);
  if (motion_busy_) {
    return false;
  }

  motion_busy_ = true;
  motion_name_ = name;
  teleop_enabled_ = false;

  {
    std::lock_guard<std::mutex> lock(preemption_mutex_);
    preempt_requested_ = false;
  }

  return true;
}

void ViroNavNode::endExclusiveMotion()
{
  std::lock_guard<std::mutex> lock(motion_mutex_);
  motion_busy_ = false;
  motion_name_.clear();
  teleop_enabled_ = false;
}

void ViroNavNode::finishMotionSafely()
{
  publishStop();
  endExclusiveMotion();
}

bool ViroNavNode::isMotionBusy() const
{
  std::lock_guard<std::mutex> lock(motion_mutex_);
  return motion_busy_;
}

std::string ViroNavNode::latestTeleopCommand() const
{
  std::lock_guard<std::mutex> lock(teleop_mutex_);
  return latest_teleop_command_;
}

void ViroNavNode::setLatestTeleopCommand(const std::string & command)
{
  std::lock_guard<std::mutex> lock(teleop_mutex_);
  latest_teleop_command_ = command;
}

rclcpp_action::GoalResponse ViroNavNode::handleNavigateToGoalGoal(
  const rclcpp_action::GoalUUID & uuid, std::shared_ptr<const NavigateToGoal::Goal> goal)
{
  (void)uuid;
  (void)goal;
  if (isMotionBusy()) {
    std::lock_guard<std::mutex> lock(preemption_mutex_);
    preempt_requested_ = true;
  }
  return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
}

rclcpp_action::CancelResponse ViroNavNode::handleNavigateToGoalCancel(
  const std::shared_ptr<GoalHandleNavigateToGoal> goal_handle)
{
  (void)goal_handle;
  return rclcpp_action::CancelResponse::ACCEPT;
}

void ViroNavNode::handleNavigateToGoalAccepted(const std::shared_ptr<GoalHandleNavigateToGoal> goal_handle)
{
  std::thread{[this, goal_handle]() { executeNavigateToGoal(goal_handle); }}.detach();
}

void ViroNavNode::executeNavigateToGoal(const std::shared_ptr<GoalHandleNavigateToGoal> goal_handle)
{
  if (!beginExclusiveMotion("navigate_to_goal")) {
    auto result = std::make_shared<NavigateToGoal::Result>();
    result->goal_reached = false;
    goal_handle->abort(result);
    return;
  }

  const auto goal = goal_handle->get_goal();
  auto feedback = std::make_shared<NavigateToGoal::Feedback>();
  auto result = std::make_shared<NavigateToGoal::Result>();

  float distance_remaining = 0.0F;

  const bool reached = followPose(
    goal->pose, distance_remaining, [goal_handle]() { return goal_handle->is_canceling(); },
    [&](float distance, bool reached_now) {
      feedback->distance_remaining = distance;
      feedback->navigation_status = reached_now ? 1 : 0;
      goal_handle->publish_feedback(feedback);
    });

  if (goal_handle->is_canceling()) {
    result->goal_reached = false;
    goal_handle->canceled(result);
    finishMotionSafely();
    return;
  }

  result->goal_reached = reached;
  finishMotionSafely();

  if (reached) {
    goal_handle->succeed(result);
  } else {
    goal_handle->abort(result);
  }
}

rclcpp_action::GoalResponse ViroNavNode::handleNavigateThroughPosesGoal(
  const rclcpp_action::GoalUUID & uuid, std::shared_ptr<const NavigateThroughPoses::Goal> goal)
{
  (void)uuid;
  (void)goal;
  if (isMotionBusy()) {
    std::lock_guard<std::mutex> lock(preemption_mutex_);
    preempt_requested_ = true;
  }
  return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
}

rclcpp_action::CancelResponse ViroNavNode::handleNavigateThroughPosesCancel(
  const std::shared_ptr<GoalHandleNavigateThroughPoses> goal_handle)
{
  (void)goal_handle;
  return rclcpp_action::CancelResponse::ACCEPT;
}

void ViroNavNode::handleNavigateThroughPosesAccepted(
  const std::shared_ptr<GoalHandleNavigateThroughPoses> goal_handle)
{
  std::thread{[this, goal_handle]() { executeNavigateThroughPoses(goal_handle); }}.detach();
}

void ViroNavNode::executeNavigateThroughPoses(
  const std::shared_ptr<GoalHandleNavigateThroughPoses> goal_handle)
{
  if (!beginExclusiveMotion("navigate_through_poses")) {
    auto result = std::make_shared<NavigateThroughPoses::Result>();
    result->success = false;
    goal_handle->abort(result);
    return;
  }

  const auto goal = goal_handle->get_goal();
  auto feedback = std::make_shared<NavigateThroughPoses::Feedback>();
  auto result = std::make_shared<NavigateThroughPoses::Result>();

  for (std::size_t index = 0; index < goal->poses.size(); ++index) {
    if (goal_handle->is_canceling()) {
      result->success = false;
      goal_handle->canceled(result);
      finishMotionSafely();
      return;
    }

    float distance_remaining = 0.0F;
    const auto & target_pose = goal->poses[index];

    const bool reached = followPose(
      target_pose, distance_remaining, [goal_handle]() { return goal_handle->is_canceling(); },
      [&](float distance, bool reached_now) {
        feedback->current_index = static_cast<int32_t>(index);
        feedback->distance_remaining = distance;
        feedback->navigation_status = reached_now ? 1 : 0;
        goal_handle->publish_feedback(feedback);
      });

    if (!reached) {
      result->success = false;
      finishMotionSafely();
      goal_handle->abort(result);
      return;
    }

    // "Navigate through poses" means the robot does not dwell at each pose.
    // It immediately continues to the next one.
  }

  result->success = true;
  feedback->navigation_status = 1;
  goal_handle->publish_feedback(feedback);
  finishMotionSafely();
  goal_handle->succeed(result);
}

rclcpp_action::GoalResponse ViroNavNode::handleSpinGoal(
  const rclcpp_action::GoalUUID & uuid, std::shared_ptr<const Spin::Goal> goal)
{
  (void)uuid;
  (void)goal;
  if (isMotionBusy()) {
    std::lock_guard<std::mutex> lock(preemption_mutex_);
    preempt_requested_ = true;
  }
  return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
}

rclcpp_action::CancelResponse ViroNavNode::handleSpinCancel(
  const std::shared_ptr<GoalHandleSpin> goal_handle)
{
  (void)goal_handle;
  return rclcpp_action::CancelResponse::ACCEPT;
}

void ViroNavNode::handleSpinAccepted(const std::shared_ptr<GoalHandleSpin> goal_handle)
{
  std::thread{[this, goal_handle]() { executeSpin(goal_handle); }}.detach();
}

void ViroNavNode::executeSpin(const std::shared_ptr<GoalHandleSpin> goal_handle)
{
  if (!beginExclusiveMotion("spin")) {
    auto result = std::make_shared<Spin::Result>();
    result->success = false;
    goal_handle->abort(result);
    return;
  }

  const auto goal = goal_handle->get_goal();
  auto feedback = std::make_shared<Spin::Feedback>();
  auto result = std::make_shared<Spin::Result>();

  const double target_angle = (goal->target_angle == 0.0) ? 2.0 * M_PI : std::fabs(goal->target_angle);
  const double angular_speed =
    (goal->angular_speed == 0.0) ? default_angular_speed_ : std::fabs(goal->angular_speed);

  geometry_msgs::msg::PoseStamped start_pose;
  if (!getMapFrameRobotPose(start_pose)) {
    result->success = false;
    finishMotionSafely();
    goal_handle->abort(result);
    return;
  }

  const double start_yaw = poseYaw(start_pose);
  rclcpp::Rate rate(std::max(10.0, viro_nav_server_loop_hz_));

  while (rclcpp::ok()) {
    if (goal_handle->is_canceling()) {
      result->success = false;
      goal_handle->canceled(result);
      finishMotionSafely();
      return;
    }

    geometry_msgs::msg::PoseStamped current_pose;
    if (!getMapFrameRobotPose(current_pose)) {
      publishStop();
      rate.sleep();
      continue;
    }

    const double rotated = angularDistance(start_yaw, poseYaw(current_pose));
    feedback->rotated_angle = rotated;
    feedback->remaining_angle = std::max(0.0, target_angle - rotated);
    feedback->navigation_status = 0;
    goal_handle->publish_feedback(feedback);

    if (rotated >= target_angle) {
      result->success = true;
      feedback->navigation_status = 1;
      goal_handle->publish_feedback(feedback);
      finishMotionSafely();
      goal_handle->succeed(result);
      return;
    }

    geometry_msgs::msg::Twist twist;
    twist.angular.z = angular_speed;
    cmd_vel_pub_->publish(twist);

    rate.sleep();
  }

  result->success = false;
  finishMotionSafely();
  goal_handle->abort(result);
}

rclcpp_action::GoalResponse ViroNavNode::handleBackupGoal(
  const rclcpp_action::GoalUUID & uuid, std::shared_ptr<const Backup::Goal> goal)
{
  (void)uuid;
  (void)goal;
  if (isMotionBusy()) {
    std::lock_guard<std::mutex> lock(preemption_mutex_);
    preempt_requested_ = true;
  }
  return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
}

rclcpp_action::CancelResponse ViroNavNode::handleBackupCancel(
  const std::shared_ptr<GoalHandleBackup> goal_handle)
{
  (void)goal_handle;
  return rclcpp_action::CancelResponse::ACCEPT;
}

void ViroNavNode::handleBackupAccepted(const std::shared_ptr<GoalHandleBackup> goal_handle)
{
  std::thread{[this, goal_handle]() { executeBackup(goal_handle); }}.detach();
}

void ViroNavNode::executeBackup(const std::shared_ptr<GoalHandleBackup> goal_handle)
{
  if (!beginExclusiveMotion("backup")) {
    auto result = std::make_shared<Backup::Result>();
    result->success = false;
    goal_handle->abort(result);
    return;
  }

  const auto goal = goal_handle->get_goal();
  auto feedback = std::make_shared<Backup::Feedback>();
  auto result = std::make_shared<Backup::Result>();

  const double target_distance = (goal->distance == 0.0) ? 0.5 : std::fabs(goal->distance);
  const double speed = (goal->speed == 0.0) ? default_linear_speed_ : std::fabs(goal->speed);

  geometry_msgs::msg::PoseStamped start_pose;
  if (!getMapFrameRobotPose(start_pose)) {
    result->success = false;
    finishMotionSafely();
    goal_handle->abort(result);
    return;
  }

  rclcpp::Rate rate(std::max(10.0, viro_nav_server_loop_hz_));

  while (rclcpp::ok()) {
    if (goal_handle->is_canceling()) {
      result->success = false;
      goal_handle->canceled(result);
      finishMotionSafely();
      return;
    }

    geometry_msgs::msg::PoseStamped current_pose;
    if (!getMapFrameRobotPose(current_pose)) {
      publishStop();
      rate.sleep();
      continue;
    }

    const double traveled = planarDistance(start_pose, current_pose);
    feedback->traveled_distance = traveled;
    feedback->remaining_distance = std::max(0.0, target_distance - traveled);
    feedback->navigation_status = 0;
    goal_handle->publish_feedback(feedback);

    if (traveled >= target_distance) {
      result->success = true;
      feedback->navigation_status = 1;
      goal_handle->publish_feedback(feedback);
      finishMotionSafely();
      goal_handle->succeed(result);
      return;
    }

    geometry_msgs::msg::Twist twist;
    twist.linear.x = -speed;
    cmd_vel_pub_->publish(twist);

    rate.sleep();
  }

  result->success = false;
  finishMotionSafely();
  goal_handle->abort(result);
}

rclcpp_action::GoalResponse ViroNavNode::handleTeleopGoal(
  const rclcpp_action::GoalUUID & uuid, std::shared_ptr<const Teleop::Goal> goal)
{
  (void)uuid;
  (void)goal;
  if (isMotionBusy()) {
    std::lock_guard<std::mutex> lock(preemption_mutex_);
    preempt_requested_ = true;
  }
  return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
}

rclcpp_action::CancelResponse ViroNavNode::handleTeleopCancel(
  const std::shared_ptr<GoalHandleTeleop> goal_handle)
{
  (void)goal_handle;
  return rclcpp_action::CancelResponse::ACCEPT;
}















// --------------------------------------------------------------------------
// NavigateToPose Action Handlers (Nav2 Compatible)
// --------------------------------------------------------------------------

rclcpp_action::GoalResponse ViroNavNode::handleNavigateToPoseGoal(
  const rclcpp_action::GoalUUID & uuid, std::shared_ptr<const NavigateToPose::Goal> goal)
{
  (void)uuid;
  (void)goal;
  if (isMotionBusy()) {
    std::lock_guard<std::mutex> lock(preemption_mutex_);
    preempt_requested_ = true;
  }
  return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
}

rclcpp_action::CancelResponse ViroNavNode::handleNavigateToPoseCancel(
  const std::shared_ptr<GoalHandleNavigateToPose> goal_handle)
{
  (void)goal_handle;
  return rclcpp_action::CancelResponse::ACCEPT;
}

void ViroNavNode::handleNavigateToPoseAccepted(const std::shared_ptr<GoalHandleNavigateToPose> goal_handle)
{
  std::thread{[this, goal_handle]() { executeNavigateToPose(goal_handle); }}.detach();
}

void ViroNavNode::executeNavigateToPose(const std::shared_ptr<GoalHandleNavigateToPose> goal_handle)
{
  if (!beginExclusiveMotion("navigate_to_pose")) {
    auto result = std::make_shared<NavigateToPose::Result>();
    goal_handle->abort(result);
    return;
  }

  const auto goal = goal_handle->get_goal();
  auto feedback = std::make_shared<NavigateToPose::Feedback>();
  auto result = std::make_shared<NavigateToPose::Result>();

  float distance_remaining = 0.0F;
  const auto start_time = now();

  const bool reached = followPose(
    goal->pose, distance_remaining, [goal_handle]() { return goal_handle->is_canceling(); },
    [&](float distance, bool reached_now) {
      if (!getMapFrameRobotPose(feedback->current_pose)) {
        feedback->current_pose = goal->pose;
      }
      feedback->distance_remaining = distance;
      feedback->navigation_time = now() - start_time;
      goal_handle->publish_feedback(feedback);
      (void)reached_now;
    });

  if (goal_handle->is_canceling()) {
    goal_handle->canceled(result);
    finishMotionSafely();
    return;
  }

  // result is std_msgs/Empty in this version, no data assignment possible.
  finishMotionSafely();

  if (reached) {
    goal_handle->succeed(result);
  } else {
    goal_handle->abort(result);
  }
}











void ViroNavNode::handleTeleopAccepted(const std::shared_ptr<GoalHandleTeleop> goal_handle)
{
  std::thread{[this, goal_handle]() { executeTeleop(goal_handle); }}.detach();
}

void ViroNavNode::executeTeleop(const std::shared_ptr<GoalHandleTeleop> goal_handle)
{
  if (!beginExclusiveMotion("teleop")) {
    auto result = std::make_shared<Teleop::Result>();
    result->success = false;
    goal_handle->abort(result);
    return;
  }

  const auto goal = goal_handle->get_goal();
  auto feedback = std::make_shared<Teleop::Feedback>();
  auto result = std::make_shared<Teleop::Result>();

  const double duration_sec = (goal->duration_sec <= 0.0) ? teleop_timeout_sec_ : goal->duration_sec;
  const double linear_speed = (goal->linear_speed == 0.0) ? default_linear_speed_ : std::fabs(goal->linear_speed);
  const double angular_speed = (goal->angular_speed == 0.0) ? default_angular_speed_ : std::fabs(goal->angular_speed);

  {
    std::lock_guard<std::mutex> lock(motion_mutex_);
    teleop_enabled_ = true;
  }

  const auto start_time = now();
  rclcpp::Rate rate(std::max(10.0, viro_nav_server_loop_hz_));

  while (rclcpp::ok()) {
    if (goal_handle->is_canceling()) {
      result->success = false;
      goal_handle->canceled(result);
      finishMotionSafely();
      return;
    }

    const double elapsed = (now() - start_time).seconds();
    if (elapsed >= duration_sec) {
      result->success = true;
      feedback->navigation_status = 1;
      goal_handle->publish_feedback(feedback);
      finishMotionSafely();
      goal_handle->succeed(result);
      return;
    }

    const std::string command = latestTeleopCommand();
    const geometry_msgs::msg::Twist twist = teleopCommandToTwist(command, linear_speed, angular_speed);
    cmd_vel_pub_->publish(twist);

    feedback->last_command = command;
    feedback->navigation_status = 0;
    goal_handle->publish_feedback(feedback);

    rate.sleep();
  }

  result->success = false;
  finishMotionSafely();
  goal_handle->abort(result);
}

rclcpp_action::GoalResponse ViroNavNode::handleWaypointFollowerGoal(
  const rclcpp_action::GoalUUID & uuid, std::shared_ptr<const WaypointFollower::Goal> goal)
{
  (void)uuid;
  (void)goal;
  if (isMotionBusy()) {
    std::lock_guard<std::mutex> lock(preemption_mutex_);
    preempt_requested_ = true;
  }
  return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
}

rclcpp_action::CancelResponse ViroNavNode::handleWaypointFollowerCancel(
  const std::shared_ptr<GoalHandleWaypointFollower> goal_handle)
{
  (void)goal_handle;
  return rclcpp_action::CancelResponse::ACCEPT;
}

void ViroNavNode::handleWaypointFollowerAccepted(
  const std::shared_ptr<GoalHandleWaypointFollower> goal_handle)
{
  std::thread{[this, goal_handle]() { executeWaypointFollower(goal_handle); }}.detach();
}

void ViroNavNode::executeWaypointFollower(
  const std::shared_ptr<GoalHandleWaypointFollower> goal_handle)
{
  if (!beginExclusiveMotion("waypoint_follower")) {
    auto result = std::make_shared<WaypointFollower::Result>();
    result->success = false;
    goal_handle->abort(result);
    return;
  }

  const auto goal = goal_handle->get_goal();
  auto feedback = std::make_shared<WaypointFollower::Feedback>();
  auto result = std::make_shared<WaypointFollower::Result>();

  const double dwell_time_sec =
    (goal->dwell_time_sec > 0.0) ? goal->dwell_time_sec : waypoint_dwell_time_sec_;

  for (std::size_t index = 0; index < goal->poses.size(); ++index) {
    if (goal_handle->is_canceling()) {
      result->success = false;
      goal_handle->canceled(result);
      finishMotionSafely();
      return;
    }

    float distance_remaining = 0.0F;
    const auto & target_pose = goal->poses[index];

    const bool reached = followPose(
      target_pose, distance_remaining, [goal_handle]() { return goal_handle->is_canceling(); },
      [&](float distance, bool reached_now) {
        feedback->current_index = static_cast<int32_t>(index);
        feedback->distance_remaining = distance;
        feedback->navigation_status = reached_now ? 1 : 0;
        goal_handle->publish_feedback(feedback);
      });

    if (!reached) {
      result->success = false;
      finishMotionSafely();
      goal_handle->abort(result);
      return;
    }

    if (dwell_time_sec > 0.0) {
      publishStop();
      rclcpp::sleep_for(std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::duration<double>(dwell_time_sec)));
    }
  }

  result->success = true;
  feedback->navigation_status = 1;
  goal_handle->publish_feedback(feedback);
  finishMotionSafely();
  goal_handle->succeed(result);
}






rclcpp_action::GoalResponse ViroNavNode::handleComputePathToPoseGoal(
  const rclcpp_action::GoalUUID & uuid, std::shared_ptr<const ComputePathToPose::Goal> goal)
{
  (void)uuid;
  (void)goal;
  // This is a calculation-only service, so no need to reject if busy with motion.
  return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
}

rclcpp_action::CancelResponse ViroNavNode::handleComputePathToPoseCancel(
  const std::shared_ptr<GoalHandleComputePathToPose> goal_handle)
{
  (void)goal_handle;
  return rclcpp_action::CancelResponse::ACCEPT;
}

void ViroNavNode::handleComputePathToPoseAccepted(const std::shared_ptr<GoalHandleComputePathToPose> goal_handle)
{
  std::thread{[this, goal_handle]() { executeComputePathToPose(goal_handle); }}.detach();
}

void ViroNavNode::executeComputePathToPose(const std::shared_ptr<GoalHandleComputePathToPose> goal_handle)
{
  const auto goal = goal_handle->get_goal();
  auto result = std::make_shared<ComputePathToPose::Result>();

  geometry_msgs::msg::PoseStamped start_pose;
  if (goal->use_start) {
    start_pose = goal->start;
  } else {
    if (!getMapFrameRobotPose(start_pose)) {
      RCLCPP_ERROR(this->get_logger(), "ComputePathToPose: Could not get robot pose");
      goal_handle->abort(result);
      return;
    }
  }

  const auto start_time = now();
  nav_msgs::msg::Path path;
  if (requestPath(start_pose, goal->goal, path, [goal_handle]() { return goal_handle->is_canceling(); })) {
    result->path = path;
    result->planning_time = now() - start_time;
    goal_handle->succeed(result);
  } else {
    RCLCPP_WARN(this->get_logger(), "ComputePathToPose: Planner failed to provide a path.");
    goal_handle->abort(result);
  }
}






}  // namespace viro_nav

#include "rclcpp_components/register_node_macro.hpp"

RCLCPP_COMPONENTS_REGISTER_NODE(viro_nav::ViroNavNode)
