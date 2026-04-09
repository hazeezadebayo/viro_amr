#ifndef VIRO_V_DOCK__V_DOCK_ICP_HPP_
#define VIRO_V_DOCK__V_DOCK_ICP_HPP_

#include <Eigen/Dense>
#include <opencv2/opencv.hpp>
#include <vector>
#include <memory>
#include <cmath>

namespace viro_v_dock {

struct Pose2D {
    double x = 0.0;
    double y = 0.0;
    double th = 0.0;
};

struct Array2D {
    std::vector<double> x;
    std::vector<double> y;
    std::vector<double> th;
};

class IterativeClosestPoint {
public:
    IterativeClosestPoint();

    void setInputScanCloud(const Eigen::MatrixXd& input_cloud);
    void setInputTargetCloud(const Eigen::MatrixXd& input_cloud);
    
    void performIcpScanMatching(double x, double y, double th);
    
    Pose2D getEstimatedPose() const { return pose_min_; }
    std::vector<Pose2D> getGeneratedTraj() const;

private:
    Eigen::MatrixXd scan_cloud_;
    Eigen::MatrixXd target_cloud_;
    cv::Mat target_mat_;
    std::unique_ptr<cv::flann::Index> kd_tree_;

    Pose2D pose_min_;
    Array2D trj_array_;
    int iteration_ = 0;
    int scan_points_num_ = 0;

    // Optimization Constants
    double translation_delta_ = 0.001;
    double rotation_delta_ = 0.001;
    double error_convergence_threshold_ = 0.000001;
    double learning_rate_ = 0.01;

    Eigen::MatrixXd transformPointCloud(const Eigen::MatrixXd& cloud, const Pose2D& pose);
    double calculateError(double tx, double ty, double th, const std::vector<int>& indices);
    
    // Core Optimization Methods
    std::pair<Pose2D, double> applyOptimizationMethod(const Pose2D& initial_pose);
    
    struct Deltas {
        double dx, dy, dth;
    };
    
    Deltas computeDelta(const Pose2D& pose, const std::vector<int>& indices);
    Eigen::Vector3d computeFirstDerivative(const Deltas& deltas, double error_value);
    
    struct Deltas2 {
        double d2x, d2y, d2th, d2xdy, d2xdth, d2ydth;
    };
    
    Deltas2 computeDelta2(const Pose2D& pose, const std::vector<int>& indices);
    Eigen::Matrix3d computeSecondDerivative(const Deltas& deltas, const Deltas2& deltas2, double error_value);
};

} // namespace viro_v_dock

#endif // VIRO_V_DOCK__V_DOCK_ICP_HPP_
