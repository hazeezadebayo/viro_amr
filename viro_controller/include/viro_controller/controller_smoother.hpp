#ifndef VIRO_CONTROLLER__CONTROLLER_SMOOTHER_HPP_
#define VIRO_CONTROLLER__CONTROLLER_SMOOTHER_HPP_

#include <geometry_msgs/msg/twist_stamped.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>

/* ============================================================
 * 📌 BASE CLASS: CONTROLLER
 * Refines raw velocity commands from planner
 * ============================================================*/
class Controller
{
public:
    virtual ~Controller() = default;

    virtual geometry_msgs::msg::TwistStamped compute(
        double v_desired, double w_desired,
        const geometry_msgs::msg::PoseStamped& pose) = 0;
};

/* ============================================================
 * PID CONTROLLER
 * ============================================================*/
class PIDController : public Controller
{
public:
    PIDController(double kp = 1.0, double ki = 0.0, double kd = 0.1);

    geometry_msgs::msg::TwistStamped compute(
        double v, double w,
        const geometry_msgs::msg::PoseStamped& pose) override;

private:
    double kp_, ki_, kd_;
    double prev_error_ = 0.0;
    double integral_ = 0.0;
};

/* ============================================================
 * P CONTROLLER
 * Simpler alternative for teaching
 * ============================================================*/
class PController : public Controller
{
public:
    explicit PController(double kp = 1.0);

    geometry_msgs::msg::TwistStamped compute(
        double v, double w,
        const geometry_msgs::msg::PoseStamped& pose) override;

private:
    double kp_;
};

#endif // VIRO_CONTROLLER__CONTROLLER_SMOOTHER_HPP_