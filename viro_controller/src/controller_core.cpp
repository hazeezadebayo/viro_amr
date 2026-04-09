#include "viro_controller/controller_core.hpp"
#include <ceres/ceres.h>
#include <algorithm>

using namespace std;

/* ============================================================
 * MPC Objective Function for Ceres
 * ============================================================*/
struct MPCObjective
{
    MPCObjective(double x0, double y0, double th0,
                 const vector<double>& px,
                 const vector<double>& py,
                 double dt, double target_v, size_t N)
        : x0_(x0), y0_(y0), th0_(th0), px_(px), py_(py),
          dt_(dt), target_v_(target_v), N_(N) {}

    template<typename T>
    bool operator()(T const* const* params, T* residual) const
    {
        T x = T(x0_);
        T y = T(y0_);
        T th = T(th0_);

        for (size_t i = 0; i < N_; i++)
        {
            T v = params[0][i];
            T w = params[1][i];

            // Predict robot motion
            x += v * cos(th) * dt_;
            y += v * sin(th) * dt_;
            th += w * dt_;

            // Tracking error
            T dx = T(px_[i]) - x;
            T dy = T(py_[i]) - y;
            T tracking_cost = dx*dx + dy*dy;

            // Velocity cost
            T velocity_cost = (v - T(target_v_)) * (v - T(target_v_));

            // Smoothness cost
            T smoothness_cost = T(0);
            if (i > 0) smoothness_cost = (w - params[1][i-1])*(w - params[1][i-1]);

            // Total cost
            residual[i] = tracking_cost + T(0.1)*velocity_cost + T(0.5)*smoothness_cost;
        }

        return true;
    }

private:
    double x0_, y0_, th0_;
    vector<double> px_, py_;
    double dt_;
    double target_v_;
    size_t N_;
};

/* ============================================================
 * MPCPlanner Implementation
 * ============================================================*/
MPCPlanner::MPCPlanner(double dt, int horizon, double target_v)
    : dt_(dt), horizon_(horizon), target_velocity_(target_v) {}

pair<vector<double>, vector<double>> MPCPlanner::solve(
    const tuple<double,double,double>& pose,
    const pair<vector<double>, vector<double>>& path)
{
    int N = min(static_cast<int>(path.first.size()), horizon_);
    vector<double> v(N, 0.0);
    vector<double> w(N, 0.0);

    // Ceres cost
    auto* cost = new ceres::DynamicAutoDiffCostFunction<MPCObjective,100>(
        new MPCObjective(get<0>(pose), get<1>(pose), get<2>(pose), path.first, path.second, dt_, target_velocity_, N));

    cost->AddParameterBlock(N);
    cost->AddParameterBlock(N);
    cost->SetNumResiduals(N);

    ceres::Problem problem;
    problem.AddResidualBlock(cost, nullptr, v.data(), w.data());

    ceres::Solver::Options options;
    options.max_num_iterations = 20;
    options.linear_solver_type = ceres::DENSE_QR;
    options.minimizer_progress_to_stdout = false;

    ceres::Solver::Summary summary;
    ceres::Solve(options, &problem, &summary);

    return {v, w};
}

/* ============================================================
 * LQRPlanner Implementation
 * ============================================================*/
LQRPlanner::LQRPlanner(double k_dist, double k_heading, double k_cross)
    : k_dist_(k_dist), k_heading_(k_heading), k_cross_(k_cross) {}

pair<vector<double>, vector<double>> LQRPlanner::solve(
    const tuple<double,double,double>& pose,
    const pair<vector<double>, vector<double>>& path)
{
    vector<double> v(1), w(1);

    double x = get<0>(pose);
    double y = get<1>(pose);
    double th = get<2>(pose);

    double tx = path.first[0];
    double ty = path.second[0];

    double dx = tx - x;
    double dy = ty - y;
    double distance_error = sqrt(dx*dx + dy*dy);

    double desired_heading = atan2(dy, dx);
    double heading_error = desired_heading - th;

    while (heading_error > M_PI) heading_error -= 2*M_PI;
    while (heading_error < -M_PI) heading_error += 2*M_PI;

    double cross_track_error = -sin(th)*dx + cos(th)*dy;

    v[0] = k_dist_ * distance_error;
    w[0] = k_heading_ * heading_error + k_cross_ * cross_track_error;

    return {v, w};
}