#ifndef VIRO_CONTROLLER__CONTROLLER_CORE_HPP_
#define VIRO_CONTROLLER__CONTROLLER_CORE_HPP_

#include <vector>
#include <tuple>
#include <cmath>

/* ============================================================
 * 📌 BASE CLASS: PLANNER
 * Polymorphic planner interface (MPC or LQR)
 * ============================================================*/
class Planner
{
public:
    virtual ~Planner() = default;

    // Solve for linear and angular velocity sequences
    virtual std::pair<std::vector<double>, std::vector<double>> solve(
        const std::tuple<double,double,double>& pose,
        const std::pair<std::vector<double>,std::vector<double>>& path) = 0;
};

/* ============================================================
 * 📌 MPC PLANNER
 * Uses optimization to generate smooth velocity commands
 * ============================================================*/
class MPCPlanner : public Planner
{
public:
    MPCPlanner(double dt = 0.1, int horizon = 10, double target_v = 0.5);

    std::pair<std::vector<double>, std::vector<double>> solve(
        const std::tuple<double,double,double>& pose,
        const std::pair<std::vector<double>,std::vector<double>>& path) override;

private:
    double dt_;
    int horizon_;
    double target_velocity_;
};

/* ============================================================
 * 📌 LQR PLANNER
 * Simple teaching-friendly LQR controller
 * ============================================================*/
class LQRPlanner : public Planner
{
public:
    LQRPlanner(double k_dist = 1.0, double k_heading = 2.0, double k_cross = 1.0);

    std::pair<std::vector<double>, std::vector<double>> solve(
        const std::tuple<double,double,double>& pose,
        const std::pair<std::vector<double>,std::vector<double>>& path) override;

private:
    double k_dist_;
    double k_heading_;
    double k_cross_;
};

#endif  // VIRO_CONTROLLER__CONTROLLER_CORE_HPP_