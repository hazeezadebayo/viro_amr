#include "viro_controller/controller_smoother.hpp"
#include <cmath>

/* ============================================================
 * PIDController
 * ============================================================*/
PIDController::PIDController(double kp, double ki, double kd)
    : kp_(kp), ki_(ki), kd_(kd), prev_error_(0.0), integral_(0.0) {}

geometry_msgs::msg::TwistStamped PIDController::compute(
    double v, double w,
    const geometry_msgs::msg::PoseStamped& /*pose*/)
{
    geometry_msgs::msg::TwistStamped twist;

    double error = w; // For teaching, simple example: control angular
    integral_ += error;
    double derivative = error - prev_error_;
    prev_error_ = error;

    twist.twist.linear.x = v;
    twist.twist.angular.z = kp_ * error + ki_ * integral_ + kd_ * derivative;

    return twist;
}

/* ============================================================
 * PController
 * ============================================================*/
PController::PController(double kp) : kp_(kp) {}

geometry_msgs::msg::TwistStamped PController::compute(
    double v, double w,
    const geometry_msgs::msg::PoseStamped& /*pose*/)
{
    geometry_msgs::msg::TwistStamped twist;

    twist.twist.linear.x = v;
    twist.twist.angular.z = kp_ * w;

    return twist;
}