
#ifndef VIRO_NAV_SERVER__VIRO_NAV_NODE_HPP_
#define VIRO_NAV_SERVER__VIRO_NAV_NODE_HPP_

/**
 * @file viro_nav_node.hpp
 * @brief Main navigation node for the viro_nav package.
 *
 * This file is intentionally written for teaching:
 *  - every responsibility is separated into small functions
 *  - reusable helpers are used instead of duplicated logic
 *  - every action remains cancellable
 *  - the code reads like a guided tour of the navigation pipeline
 *
 * The node does not solve planning or control itself.
 * Instead, it asks the planner service for a path and the controller
 * service for a velocity command.
 */

struct Params
{
  double viro_nav_server_loop_hz;
  double goal_tolerance_xy;
  double goal_tolerance_yaw;
  double publish_stop_velocity_hz;
};

#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>

#include "viro_nav_msgs/action/backup.hpp"
#include "viro_nav_msgs/action/navigate_through_poses.hpp"
#include "viro_nav_msgs/action/navigate_to_goal.hpp"
#include "viro_nav_msgs/action/spin.hpp"
#include "viro_nav_msgs/action/teleop.hpp"
#include "viro_nav_msgs/action/waypoint_follower.hpp"
#include "nav2_msgs/action/compute_path_to_pose.hpp"
#include "nav2_msgs/action/navigate_to_pose.hpp"

#include "viro_nav_msgs/srv/get_path.hpp"
#include "viro_nav_msgs/srv/get_twist.hpp"

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <nav_msgs/msg/path.hpp>
#include <std_msgs/msg/string.hpp>

#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

#include <chrono>
#include <condition_variable>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

namespace viro_nav
{

using NavigateToGoal = viro_nav_msgs::action::NavigateToGoal;
using NavigateThroughPoses = viro_nav_msgs::action::NavigateThroughPoses;
using Spin = viro_nav_msgs::action::Spin;
using Backup = viro_nav_msgs::action::Backup;
using Teleop = viro_nav_msgs::action::Teleop;
using WaypointFollower = viro_nav_msgs::action::WaypointFollower;
using ComputePathToPose = nav2_msgs::action::ComputePathToPose;
using NavigateToPose = nav2_msgs::action::NavigateToPose;

using GoalHandleNavigateToGoal = rclcpp_action::ServerGoalHandle<NavigateToGoal>;
using GoalHandleNavigateThroughPoses = rclcpp_action::ServerGoalHandle<NavigateThroughPoses>;
using GoalHandleSpin = rclcpp_action::ServerGoalHandle<Spin>;
using GoalHandleBackup = rclcpp_action::ServerGoalHandle<Backup>;
using GoalHandleTeleop = rclcpp_action::ServerGoalHandle<Teleop>;
using GoalHandleWaypointFollower = rclcpp_action::ServerGoalHandle<WaypointFollower>;
using GoalHandleComputePathToPose = rclcpp_action::ServerGoalHandle<ComputePathToPose>;
using GoalHandleNavigateToPose = rclcpp_action::ServerGoalHandle<NavigateToPose>;

/**
 * @brief Navigation node that connects global planning and local control.
 *
 * The node handles six behaviors:
 *  - navigate_to_goal
 *  - navigate_through_poses
 *  - waypoint_follower
 *  - spin
 *  - backup
 *  - teleop
 *
 * The goal is to keep the math and behavior logic reusable so the code
 * is easy to teach and easy to extend later.
 */
class ViroNavNode : public rclcpp::Node
{
public:
  explicit ViroNavNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());
  ~ViroNavNode() override;

private:
  // --------------------------------------------------------------------------
  // Startup and configuration
  // --------------------------------------------------------------------------

  void getParam();
  void initTf();
  void initPublisher();
  void initSubscription();
  void initServiceClient();
  void initActionServer();
  void initTimer();

  // --------------------------------------------------------------------------
  // Shared navigation helpers
  // --------------------------------------------------------------------------

  bool getMapFrameRobotPose(geometry_msgs::msg::PoseStamped & map_frame_robot_pose);

  bool requestPath(
    const geometry_msgs::msg::PoseStamped & start, const geometry_msgs::msg::PoseStamped & goal,
    nav_msgs::msg::Path & path, const std::function<bool()> & cancel_checker = nullptr);

  bool requestTwist(
    const geometry_msgs::msg::PoseStamped & robot_pose, const nav_msgs::msg::Path & path,
    geometry_msgs::msg::Twist & twist, const std::function<bool()> & cancel_checker = nullptr);

  void publishStop();

  static double normalizeAngle(double yaw);
  double angularDistance(double from_yaw, double to_yaw) const;
  double planarDistance(
    const geometry_msgs::msg::PoseStamped & a, const geometry_msgs::msg::PoseStamped & b) const;

  bool isGoalReached(
    const geometry_msgs::msg::PoseStamped & current_pose,
    const geometry_msgs::msg::PoseStamped & goal_pose, float & distance_remaining) const;

  template<typename FeedbackCallbackT>
  bool followPose(
    const geometry_msgs::msg::PoseStamped & goal, float & distance_remaining,
    const std::function<bool()> & cancel_checker, FeedbackCallbackT && feedback_callback);

  bool followPoseSequence(
    const std::vector<geometry_msgs::msg::PoseStamped> & poses, bool stop_at_each_pose,
    double dwell_time_sec, const std::function<bool()> & cancel_checker);

protected:
  double poseYaw(const geometry_msgs::msg::PoseStamped & pose) const;

  bool performSpin(double target_angle, double angular_speed, const std::function<bool()> & cancel_checker);
  bool performBackup(double target_distance, double speed, const std::function<bool()> & cancel_checker);
  bool performTeleop(
    double duration_sec, double linear_speed, double angular_speed,
    const std::function<bool()> & cancel_checker);

  geometry_msgs::msg::Twist teleopCommandToTwist(
    const std::string & command, double linear_speed, double angular_speed) const;

  bool beginExclusiveMotion(const std::string & name);
  void endExclusiveMotion();
  void finishMotionSafely();
  bool isMotionBusy() const;

  std::string latestTeleopCommand() const;
  void setLatestTeleopCommand(const std::string & command);

  // --------------------------------------------------------------------------
  // Action server callbacks
  // --------------------------------------------------------------------------

  rclcpp_action::GoalResponse handleNavigateToGoalGoal(
    const rclcpp_action::GoalUUID & uuid, std::shared_ptr<const NavigateToGoal::Goal> goal);
  rclcpp_action::CancelResponse handleNavigateToGoalCancel(
    const std::shared_ptr<GoalHandleNavigateToGoal> goal_handle);
  void handleNavigateToGoalAccepted(const std::shared_ptr<GoalHandleNavigateToGoal> goal_handle);
  void executeNavigateToGoal(const std::shared_ptr<GoalHandleNavigateToGoal> goal_handle);

  rclcpp_action::GoalResponse handleNavigateThroughPosesGoal(
    const rclcpp_action::GoalUUID & uuid, std::shared_ptr<const NavigateThroughPoses::Goal> goal);
  rclcpp_action::CancelResponse handleNavigateThroughPosesCancel(
    const std::shared_ptr<GoalHandleNavigateThroughPoses> goal_handle);
  void handleNavigateThroughPosesAccepted(
    const std::shared_ptr<GoalHandleNavigateThroughPoses> goal_handle);
  void executeNavigateThroughPoses(
    const std::shared_ptr<GoalHandleNavigateThroughPoses> goal_handle);

  rclcpp_action::GoalResponse handleSpinGoal(
    const rclcpp_action::GoalUUID & uuid, std::shared_ptr<const Spin::Goal> goal);
  rclcpp_action::CancelResponse handleSpinCancel(
    const std::shared_ptr<GoalHandleSpin> goal_handle);
  void handleSpinAccepted(const std::shared_ptr<GoalHandleSpin> goal_handle);
  void executeSpin(const std::shared_ptr<GoalHandleSpin> goal_handle);

  rclcpp_action::GoalResponse handleBackupGoal(
    const rclcpp_action::GoalUUID & uuid, std::shared_ptr<const Backup::Goal> goal);
  rclcpp_action::CancelResponse handleBackupCancel(
    const std::shared_ptr<GoalHandleBackup> goal_handle);
  void handleBackupAccepted(const std::shared_ptr<GoalHandleBackup> goal_handle);
  void executeBackup(const std::shared_ptr<GoalHandleBackup> goal_handle);

  rclcpp_action::GoalResponse handleTeleopGoal(
    const rclcpp_action::GoalUUID & uuid, std::shared_ptr<const Teleop::Goal> goal);
  rclcpp_action::CancelResponse handleTeleopCancel(
    const std::shared_ptr<GoalHandleTeleop> goal_handle);
  void handleTeleopAccepted(const std::shared_ptr<GoalHandleTeleop> goal_handle);
  void executeTeleop(const std::shared_ptr<GoalHandleTeleop> goal_handle);

  rclcpp_action::GoalResponse handleWaypointFollowerGoal(
    const rclcpp_action::GoalUUID & uuid, std::shared_ptr<const WaypointFollower::Goal> goal);
  rclcpp_action::CancelResponse handleWaypointFollowerCancel(
    const std::shared_ptr<GoalHandleWaypointFollower> goal_handle);
  void handleWaypointFollowerAccepted(const std::shared_ptr<GoalHandleWaypointFollower> goal_handle);
  void executeWaypointFollower(const std::shared_ptr<GoalHandleWaypointFollower> goal_handle);

  rclcpp_action::GoalResponse handleComputePathToPoseGoal(
    const rclcpp_action::GoalUUID & uuid, std::shared_ptr<const ComputePathToPose::Goal> goal);
  rclcpp_action::CancelResponse handleComputePathToPoseCancel(
    const std::shared_ptr<GoalHandleComputePathToPose> goal_handle);
  void handleComputePathToPoseAccepted(const std::shared_ptr<GoalHandleComputePathToPose> goal_handle);
  void executeComputePathToPose(const std::shared_ptr<GoalHandleComputePathToPose> goal_handle);

  rclcpp_action::GoalResponse handleNavigateToPoseGoal(
    const rclcpp_action::GoalUUID & uuid, std::shared_ptr<const NavigateToPose::Goal> goal);
  rclcpp_action::CancelResponse handleNavigateToPoseCancel(
    const std::shared_ptr<GoalHandleNavigateToPose> goal_handle);
  void handleNavigateToPoseAccepted(const std::shared_ptr<GoalHandleNavigateToPose> goal_handle);
  void executeNavigateToPose(const std::shared_ptr<GoalHandleNavigateToPose> goal_handle);

  // --------------------------------------------------------------------------
  // ROS interfaces
  // --------------------------------------------------------------------------

  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_pub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr teleop_command_sub_;

  rclcpp_action::Server<NavigateToGoal>::SharedPtr navigate_to_goal_action_server_;
  rclcpp_action::Server<NavigateThroughPoses>::SharedPtr navigate_through_poses_action_server_;
  rclcpp_action::Server<Spin>::SharedPtr spin_action_server_;
  rclcpp_action::Server<Backup>::SharedPtr backup_action_server_;
  rclcpp_action::Server<Teleop>::SharedPtr teleop_action_server_;
  rclcpp_action::Server<WaypointFollower>::SharedPtr waypoint_follower_action_server_;
  rclcpp_action::Server<ComputePathToPose>::SharedPtr compute_path_to_pose_action_server_;
  rclcpp_action::Server<NavigateToPose>::SharedPtr navigate_to_pose_action_server_;

  rclcpp::Client<viro_nav_msgs::srv::GetPath>::SharedPtr get_path_client_;
  rclcpp::Client<viro_nav_msgs::srv::GetTwist>::SharedPtr get_twist_client_;

  rclcpp::TimerBase::SharedPtr stop_velocity_publish_timer_;

  Params params_;

  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;

  // --------------------------------------------------------------------------
  // Runtime state
  // --------------------------------------------------------------------------

  geometry_msgs::msg::Twist zero_twist_;
  nav_msgs::msg::Path current_path_;
  geometry_msgs::msg::PoseStamped current_pose_;
  geometry_msgs::msg::PoseStamped previous_pose_;
  geometry_msgs::msg::PoseStamped active_goal_pose_;

  mutable std::mutex motion_mutex_;
  mutable std::mutex teleop_mutex_;

  bool motion_busy_{false};
  std::string motion_name_;
  bool preempt_requested_{false};
  std::string latest_teleop_command_{"stop"};
  bool teleop_enabled_{false};

  mutable std::mutex preemption_mutex_;

  // --------------------------------------------------------------------------
  // Parameters and defaults
  // --------------------------------------------------------------------------

  double viro_nav_server_loop_hz_{10.0};
  double goal_tolerance_xy_{0.25};
  double goal_tolerance_yaw_{0.35};
  double publish_stop_velocity_ms_{100.0};

  double default_linear_speed_{0.20};
  double default_angular_speed_{0.70};
  double teleop_timeout_sec_{10.0};
  double waypoint_dwell_time_sec_{0.0};
  double control_retry_sleep_ms_{50.0};

  std::string map_frame_{"map"};
  std::string odom_frame_{"odom"};
  std::string robot_frame_{"base_link"};
};

}  // namespace viro_nav

template<typename FeedbackCallbackT>
bool viro_nav::ViroNavNode::followPose(
  const geometry_msgs::msg::PoseStamped & goal, float & distance_remaining,
  const std::function<bool()> & cancel_checker, FeedbackCallbackT && feedback_callback)
{
  rclcpp::Rate loop_rate(std::max(1.0, viro_nav_server_loop_hz_));

  while (rclcpp::ok()) {
    if (cancel_checker()) {
      publishStop();
      return false;
    }

    {
      std::lock_guard<std::mutex> lock(preemption_mutex_);
      if (preempt_requested_) {
        RCLCPP_INFO(this->get_logger(), "Navigation goal preempted by new request.");
        publishStop();
        return false;
      }
    }

    geometry_msgs::msg::PoseStamped robot_pose;
    if (!getMapFrameRobotPose(robot_pose)) {
      publishStop();
      rclcpp::sleep_for(std::chrono::milliseconds(static_cast<int>(control_retry_sleep_ms_)));
      continue;
    }

    const bool reached_now = isGoalReached(robot_pose, goal, distance_remaining);
    feedback_callback(distance_remaining, reached_now);

    if (reached_now) {
      RCLCPP_INFO(this->get_logger(), "Navigation goal reached!");
      publishStop();
      return true;
    }

    geometry_msgs::msg::Twist twist;
    if (distance_remaining > goal_tolerance_xy_) {
      // Phase 1: Normal Navigation (Planning + Control)
      nav_msgs::msg::Path path;
      if (!requestPath(robot_pose, goal, path, cancel_checker)) {
        RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 2000, "Planner failed to provide a path.");
        publishStop();
        rclcpp::sleep_for(std::chrono::milliseconds(static_cast<int>(control_retry_sleep_ms_)));
        continue;
      }

      if (!requestTwist(robot_pose, path, twist, cancel_checker)) {
        RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 2000, "Controller failed to provide a twist.");
        publishStop();
        rclcpp::sleep_for(std::chrono::milliseconds(static_cast<int>(control_retry_sleep_ms_)));
        continue;
      }
    } else {
      // Phase 2: Final Orientation (XY is within tolerance, but Yaw is not)
      RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 5000, "XY within tolerance. Manually rotating to goal...");
      const double current_yaw = poseYaw(robot_pose);
      const double goal_yaw = poseYaw(goal);
      const double yaw_error = angularDistance(current_yaw, goal_yaw);
      
      twist.linear.x = 0.0;
      twist.angular.z = std::clamp(1.5 * yaw_error, -0.4, 0.4);
    }

    cmd_vel_pub_->publish(twist);

    // Safety check: if robot is effectively stopped and within XY tolerance, we are done
    if (std::abs(twist.linear.x) < 0.04 && std::abs(twist.angular.z) < 0.04 && distance_remaining < goal_tolerance_xy_) {
      RCLCPP_INFO(this->get_logger(), "Navigation sequence complete (stopped near goal).");
      publishStop();
      return true;
    }

    loop_rate.sleep();
  }

  publishStop();
  return false;
}

#endif  // VIRO_NAV_SERVER__VIRO_NAV_NODE_HPP_
