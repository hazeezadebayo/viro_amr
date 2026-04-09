#include "viro_v_dock/v_dock_icp.hpp"
#include <iostream>

namespace viro_v_dock {

IterativeClosestPoint::IterativeClosestPoint() {}

void IterativeClosestPoint::setInputScanCloud(const Eigen::MatrixXd& input_cloud) {
    scan_cloud_ = input_cloud;
    scan_points_num_ = input_cloud.rows();
}

void IterativeClosestPoint::setInputTargetCloud(const Eigen::MatrixXd& input_cloud) {
    target_cloud_ = input_cloud;
    
    // Convert Eigen to OpenCV Mat for FLANN
    target_mat_ = cv::Mat(target_cloud_.rows(), 2, CV_32F);
    for (int i = 0; i < target_cloud_.rows(); ++i) {
        target_mat_.at<float>(i, 0) = static_cast<float>(target_cloud_(i, 0));
        target_mat_.at<float>(i, 1) = static_cast<float>(target_cloud_(i, 1));
    }
    
    kd_tree_ = std::make_unique<cv::flann::Index>(target_mat_, cv::flann::KDTreeIndexParams(4));
}

Eigen::MatrixXd IterativeClosestPoint::transformPointCloud(const Eigen::MatrixXd& cloud, const Pose2D& pose) {
    Eigen::MatrixXd transformed = Eigen::MatrixXd::Zero(cloud.rows(), 2);
    double cos_th = std::cos(pose.th);
    double sin_th = std::sin(pose.th);
    
    for (int i = 0; i < cloud.rows(); ++i) {
        double cx = cloud(i, 0);
        double cy = cloud(i, 1);
        transformed(i, 0) = cos_th * cx - sin_th * cy + pose.x;
        transformed(i, 1) = sin_th * cx + cos_th * cy + pose.y;
    }
    return transformed;
}

double IterativeClosestPoint::calculateError(double tx, double ty, double th, const std::vector<int>& indices) {
    double error = 0.0;
    double cos_th = std::cos(th);
    double sin_th = std::sin(th);
    
    for (size_t i = 0; i < indices.size(); ++i) {
        int idx = indices[i];
        double cx = scan_cloud_(i, 0);
        double cy = scan_cloud_(i, 1);
        double tar_x = target_cloud_(idx, 0);
        double tar_y = target_cloud_(idx, 1);
        
        double x = cos_th * cx - sin_th * cy + tx;
        double y = sin_th * cx + cos_th * cy + ty;
        
        error += std::pow(x - tar_x, 2) + std::pow(y - tar_y, 2);
    }
    return error / scan_points_num_;
}

void IterativeClosestPoint::performIcpScanMatching(double x, double y, double th) {
    pose_min_.x = x;
    pose_min_.y = y;
    pose_min_.th = th;
    
    trj_array_.x.push_back(x);
    trj_array_.y.push_back(y);
    trj_array_.th.push_back(th);
    
    Pose2D initial_pose = pose_min_;
    double error_value = 0.0;
    double error_value_min = 10000.0;
    double error_value_prev = 10000.0;
    
    iteration_ = 1;
    while (true) {
        auto result = applyOptimizationMethod(initial_pose);
        Pose2D new_pose = result.first;
        error_value = result.second;
        
        if (iteration_ > 1 && std::abs(error_value_prev - error_value) < error_convergence_threshold_) {
            break;
        }
        
        error_value_prev = error_value;
        initial_pose = new_pose;
        
        if (error_value < error_value_min) {
            error_value_min = error_value;
            pose_min_ = new_pose;
            trj_array_.x.push_back(pose_min_.x);
            trj_array_.y.push_back(pose_min_.y);
            trj_array_.th.push_back(pose_min_.th);
        }
        
        if (iteration_ > 30) break;
        iteration_++;
    }
}

std::pair<Pose2D, double> IterativeClosestPoint::applyOptimizationMethod(const Pose2D& initial_pose) {
    Eigen::MatrixXd source_cloud = transformPointCloud(scan_cloud_, initial_pose);
    
    // Find nearest neighbors using FLANN
    cv::Mat queries(source_cloud.rows(), 2, CV_32F);
    for (int i = 0; i < source_cloud.rows(); ++i) {
        queries.at<float>(i, 0) = static_cast<float>(source_cloud(i, 0));
        queries.at<float>(i, 1) = static_cast<float>(source_cloud(i, 1));
    }
    
    cv::Mat indices_mat, dists_mat;
    kd_tree_->knnSearch(queries, indices_mat, dists_mat, 1, cv::flann::SearchParams(32));
    
    std::vector<int> indices(source_cloud.rows());
    double total_dist = 0.0;
    for (int i = 0; i < source_cloud.rows(); ++i) {
        indices[i] = indices_mat.at<int>(i, 0);
        total_dist += dists_mat.at<float>(i, 0); // distance squared from FLANN
    }
    double error_value = total_dist / scan_points_num_;
    
    Pose2D t = initial_pose;
    
    Deltas deltas = computeDelta(t, indices);
    Eigen::Vector3d first_derivative = computeFirstDerivative(deltas, error_value);
    
    Deltas2 deltas2 = computeDelta2(t, indices);
    Eigen::Matrix3d hessian = computeSecondDerivative(deltas, deltas2, error_value);
    
    // Invert Hessian (pseudo-inverse like numpy.linalg.pinv)
    Eigen::Vector3d pose_update = hessian.completeOrthogonalDecomposition().pseudoInverse() * (-first_derivative);
    
    t.x += pose_update(0);
    t.y += pose_update(1);
    t.th += pose_update(2);
    
    double error_min = calculateError(t.x, t.y, t.th, indices);
    return {t, error_min};
}

IterativeClosestPoint::Deltas IterativeClosestPoint::computeDelta(const Pose2D& pose, const std::vector<int>& indices) {
    return {
        calculateError(pose.x + translation_delta_, pose.y, pose.th, indices),
        calculateError(pose.x, pose.y + translation_delta_, pose.th, indices),
        calculateError(pose.x, pose.y, pose.th + rotation_delta_, indices)
    };
}

Eigen::Vector3d IterativeClosestPoint::computeFirstDerivative(const Deltas& deltas, double error_value) {
    Eigen::Vector3d f;
    f(0) = (deltas.dx - error_value) / translation_delta_;
    f(1) = (deltas.dy - error_value) / translation_delta_;
    f(2) = (deltas.dth - error_value) / rotation_delta_;
    return f;
}

IterativeClosestPoint::Deltas2 IterativeClosestPoint::computeDelta2(const Pose2D& pose, const std::vector<int>& indices) {
    return {
        calculateError(pose.x + 2 * translation_delta_, pose.y, pose.th, indices),
        calculateError(pose.x, pose.y + 2 * translation_delta_, pose.th, indices),
        calculateError(pose.x, pose.y, pose.th + 2 * rotation_delta_, indices),
        calculateError(pose.x + translation_delta_, pose.y + translation_delta_, pose.th, indices),
        calculateError(pose.x + translation_delta_, pose.y, pose.th + rotation_delta_, indices),
        calculateError(pose.x, pose.y + translation_delta_, pose.th + rotation_delta_, indices)
    };
}

Eigen::Matrix3d IterativeClosestPoint::computeSecondDerivative(const Deltas& deltas, const Deltas2& deltas2, double error_value) {
    Eigen::Matrix3d H;
    double td2 = std::pow(translation_delta_, 2);
    double rd2 = std::pow(rotation_delta_, 2);
    double trd = translation_delta_ * rotation_delta_;
    
    H(0, 0) = (deltas2.d2x - 2 * deltas.dx + error_value) / td2;
    H(1, 1) = (deltas2.d2y - 2 * deltas.dy + error_value) / td2;
    H(2, 2) = (deltas2.d2th - 2 * deltas.dth + error_value) / rd2;
    
    double dEtxty = (deltas2.d2xdy - deltas.dy - deltas.dx + error_value) / td2;
    double dEtxth = (deltas2.d2xdth - deltas.dth - deltas.dx + error_value) / trd;
    double dEtyth = (deltas2.d2ydth - deltas.dth - deltas.dy + error_value) / trd;
    
    H(0, 1) = H(1, 0) = dEtxty;
    H(0, 2) = H(2, 0) = dEtxth;
    H(1, 2) = H(2, 1) = dEtyth;
    
    return H;
}

std::vector<Pose2D> IterativeClosestPoint::getGeneratedTraj() const {
    std::vector<Pose2D> traj;
    for (size_t i = 0; i < trj_array_.x.size(); ++i) {
        traj.push_back({trj_array_.x[i], trj_array_.y[i], trj_array_.th[i]});
    }
    return traj;
}

} // namespace viro_v_dock
