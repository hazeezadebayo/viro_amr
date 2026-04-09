#include "viro_localization/viro_vio.hpp"
#include <rclcpp_components/register_node_macro.hpp>

namespace viro_nav {

// ---------------------------------------------------------
// IMU IMPLEMENTATION
// ---------------------------------------------------------
void IMU::propagate(const sensor_msgs::msg::Imu::SharedPtr msg) {
    double current_time = msg->header.stamp.sec + msg->header.stamp.nanosec * 1e-9;
    if (last_imu_time_ < 0) {
        last_imu_time_ = current_time;
        return;
    }
    
    double dt = current_time - last_imu_time_;
    last_imu_time_ = current_time;
    
    if (dt <= 0 || dt > 0.1) return;
    imu_initialized_ = true;

    Vector3d am(msg->linear_acceleration.x, msg->linear_acceleration.y, msg->linear_acceleration.z);
    Vector3d wm(msg->angular_velocity.x, msg->angular_velocity.y, msg->angular_velocity.z);

    Vector3d unbias_gyro = wm - bg_;
    Vector3d unbias_acc  = orientation_ * (am - ba_) + gravity_;

    position_ += velocity_ * dt + 0.5 * unbias_acc * dt * dt;
    velocity_ += unbias_acc * dt;

    Quaterniond dq;
    dq.w() = 1.0;
    dq.vec() = 0.5 * unbias_gyro * dt;
    dq.normalize();
    orientation_ = (orientation_ * dq).normalized();
}

// ---------------------------------------------------------
// CAMERA IMPLEMENTATION
// ---------------------------------------------------------
bool Camera::processFrame(const sensor_msgs::msg::Image::SharedPtr msg) {
    cv_bridge::CvImagePtr cv_ptr;
    try {
        cv_ptr = cv_bridge::toCvCopy(msg, sensor_msgs::image_encodings::MONO8);
    } catch (cv_bridge::Exception& e) {
        return false;
    }

    cv::Mat current_image = cv_ptr->image;
    if (prev_image_.empty()) {
        cv::goodFeaturesToTrack(current_image, prev_pts_, 500, 0.01, 30);
        prev_image_ = current_image;
        return false;
    }

    vector<cv::Point2f> curr_pts;
    vector<uchar> status;
    vector<float> err;

    if (prev_pts_.empty()) {
        cv::goodFeaturesToTrack(current_image, prev_pts_, 500, 0.01, 30);
        prev_image_ = current_image;
        return false;
    }

    cv::calcOpticalFlowPyrLK(prev_image_, current_image, prev_pts_, curr_pts, status, err);

    vector<cv::Point2f> good_prev, good_curr;
    vector<cv::Point3f> good_3d;
    
    bool use_pnp = camera_initialized_ && (points_3d_.size() == prev_pts_.size());

    for (size_t i = 0; i < status.size(); i++) {
        if (status[i]) {
            good_prev.push_back(prev_pts_[i]);
            good_curr.push_back(curr_pts[i]);
            if (use_pnp) good_3d.push_back(points_3d_[i]);
        }
    }

    if (good_prev.size() < 12) {
        camera_initialized_ = false;
        cv::goodFeaturesToTrack(current_image, prev_pts_, 500, 0.01, 30);
        prev_image_ = current_image;
        return false;
    }

    if (!camera_initialized_) {
        cv::Mat mask;
        cv::Mat E = cv::findEssentialMat(good_curr, good_prev, K_, cv::RANSAC, 0.99, 1.0, mask);
        if (E.rows == 3 && E.cols == 3) {
            cv::Mat R, t;
            cv::recoverPose(E, good_curr, good_prev, K_, R, t, mask);
            
            cv::Mat P0 = K_ * cv::Mat::eye(3, 4, CV_64F);
            cv::Mat P1(3, 4, CV_64F);
            R.copyTo(P1.rowRange(0, 3).colRange(0, 3));
            t.copyTo(P1.rowRange(0, 3).col(3));
            P1 = K_ * P1;

            vector<cv::Point2f> inlier_prev, inlier_curr;
            for (int i = 0; i < mask.rows; i++) {
                if (mask.at<uchar>(i)) {
                    inlier_prev.push_back(good_prev[i]);
                    inlier_curr.push_back(good_curr[i]);
                }
            }

            if (inlier_prev.empty() || inlier_curr.empty()) {
                camera_initialized_ = false;
                prev_pts_ = good_curr;
                prev_image_ = current_image;
                return false;
            }

            cv::Mat pts_4d;
            cv::triangulatePoints(P0, P1, cv::Mat(inlier_prev).reshape(2), cv::Mat(inlier_curr).reshape(2), pts_4d);

            points_3d_.clear();
            for (int i = 0; i < pts_4d.cols; i++) {
                cv::Mat x = pts_4d.col(i);
                double w = x.at<double>(3, 0);
                if (std::abs(w) > 1e-6) x /= w;
                points_3d_.push_back(cv::Point3f(x.at<double>(0, 0), x.at<double>(1, 0), x.at<double>(2, 0)));
            }

            prev_pts_ = inlier_curr;
            camera_initialized_ = true;
            
            t_abs_ = t_abs_ + R_abs_ * t;
            R_abs_ = R_abs_ * R;
        }
    } else {
        cv::Mat rvec, tvec, inliers;
        cv::solvePnPRansac(good_3d, good_curr, K_, cv::noArray(), rvec, tvec, false, 100, 8.0, 0.99, inliers);
        
        cv::Mat R;
        cv::Rodrigues(rvec, R);
        
        R_abs_ = R.t();
        t_abs_ = -R.t() * tvec;

        vector<cv::Point2f> tracked_curr;
        vector<cv::Point3f> tracked_3d;
        for (int i = 0; i < inliers.rows; i++) {
            int idx = inliers.at<int>(i);
            tracked_curr.push_back(good_curr[idx]);
            tracked_3d.push_back(good_3d[idx]);
        }

        if (tracked_curr.size() < 100) {
            camera_initialized_ = false;
        }

        prev_pts_ = tracked_curr;
        points_3d_ = tracked_3d;
    }

    if (!std::isfinite(t_abs_.at<double>(0, 0)) || !std::isfinite(R_abs_.at<double>(0, 0))) {
        t_abs_ = cv::Mat::zeros(3, 1, CV_64F);
        R_abs_ = cv::Mat::eye(3, 3, CV_64F);
        camera_initialized_ = false;
        return false;
    }

    prev_image_ = current_image;
    return true;
}

Eigen::Vector3d Camera::getCamPosition() {
    return Eigen::Vector3d(t_abs_.at<double>(0), t_abs_.at<double>(1), t_abs_.at<double>(2));
}

Eigen::Quaterniond Camera::getCamOrientation() {
    Eigen::Matrix3d R_eigen;
    cv::cv2eigen(R_abs_, R_eigen);
    return Eigen::Quaterniond(R_eigen);
}

// ---------------------------------------------------------
// ViroVIO IMPLEMENTATION
// ---------------------------------------------------------
ViroVIO::ViroVIO(const rclcpp::NodeOptions & options) : Node("viro_vio_node", options) {
    this->declare_parameter<std::string>("camera_topic", "/camera/rgb/image_raw");
    this->declare_parameter<std::string>("imu_topic", "/imu");

    std::string camera_topic = this->get_parameter("camera_topic").as_string();
    std::string imu_topic = this->get_parameter("imu_topic").as_string();

    imu_sub_ = this->create_subscription<sensor_msgs::msg::Imu>(
        imu_topic, rclcpp::QoS(100).best_effort(),
        std::bind(&ViroVIO::imuCallback, this, std::placeholders::_1)
    );

    camera_sub_ = this->create_subscription<sensor_msgs::msg::Image>(
        camera_topic, 10,
        std::bind(&ViroVIO::cameraCallback, this, std::placeholders::_1)
    );

    pose_pub_ = this->create_publisher<geometry_msgs::msg::PoseWithCovarianceStamped>("vio_pose", 10);

    RCLCPP_INFO(this->get_logger(), "Mathematical VIO Component Initialized.");
}

void ViroVIO::publishPose(const Eigen::Vector3d& pos, const Eigen::Quaterniond& orient) {
    geometry_msgs::msg::PoseWithCovarianceStamped msg;
    msg.header.stamp = this->now();
    msg.header.frame_id = "odom"; 
    
    msg.pose.pose.position.x = pos.x();
    msg.pose.pose.position.y = pos.y();
    msg.pose.pose.position.z = pos.z();
    
    msg.pose.pose.orientation.x = orient.x();
    msg.pose.pose.orientation.y = orient.y();
    msg.pose.pose.orientation.z = orient.z();
    msg.pose.pose.orientation.w = orient.w();

    for (int i = 0; i < 36; i++) msg.pose.covariance[i] = 0.0;
    msg.pose.covariance[0] = 0.1;  
    msg.pose.covariance[7] = 0.1;  
    msg.pose.covariance[14] = 0.1; 
    msg.pose.covariance[21] = 0.1; 
    msg.pose.covariance[28] = 0.1; 
    msg.pose.covariance[35] = 0.1; 
    
    if (std::isfinite(pos.x()) && std::isfinite(pos.y()) && std::isfinite(pos.z()) &&
        std::isfinite(orient.w()) && std::isfinite(orient.x()) && std::isfinite(orient.y()) && std::isfinite(orient.z())) {
        pose_pub_->publish(msg);
    } else {
        RCLCPP_WARN(this->get_logger(), "VIO produced non-finite pose! Skipping...");
    }
}

void ViroVIO::imuCallback(const sensor_msgs::msg::Imu::SharedPtr msg) {
    std::lock_guard<std::mutex> lock(state_mutex_);
    this->propagate(msg);
    if (imu_initialized_ && !camera_initialized_) {
        publishPose(position_, orientation_);
    }
}

void ViroVIO::cameraCallback(const sensor_msgs::msg::Image::SharedPtr msg) {
    std::lock_guard<std::mutex> lock(state_mutex_);
    if (this->processFrame(msg)) {
        fuseData();
    }
}

void ViroVIO::fuseData() {
    if (!imu_initialized_ && camera_initialized_) {
        publishPose(getCamPosition(), getCamOrientation());
    } else if (imu_initialized_ && !camera_initialized_) {
        publishPose(position_, orientation_);
    } else if (imu_initialized_ && camera_initialized_) {
        double alpha = 0.05; 
        position_ = position_ * (1.0 - alpha) + getCamPosition() * alpha;
        orientation_ = orientation_.slerp(alpha, getCamOrientation());
        publishPose(position_, orientation_);
    }
}

} // namespace viro_nav

RCLCPP_COMPONENTS_REGISTER_NODE(viro_nav::ViroVIO)

// Standalone main
