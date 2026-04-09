#ifndef VIRO_LOCALIZATION__VIRO_VIO_HPP_
#define VIRO_LOCALIZATION__VIRO_VIO_HPP_

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <cv_bridge/cv_bridge.h>

#include <opencv2/opencv.hpp>
#include <opencv2/video/tracking.hpp>
#include <opencv2/calib3d.hpp>
#include <Eigen/Dense>
#include <Eigen/Geometry>
#include <opencv2/core/eigen.hpp>
#include <vector>
#include <mutex>
#include <cmath>

namespace viro_nav {

using namespace Eigen;
using namespace std;

// ---------------------------------------------------------
// IMU ESTIMATOR CLASS (KINEMATICS)
// ---------------------------------------------------------
class IMU {
protected:
    Vector3d position_ = Vector3d::Zero();
    Vector3d velocity_ = Vector3d::Zero();
    Quaterniond orientation_ = Quaterniond::Identity();
    Vector3d bg_ = Vector3d::Zero();
    Vector3d ba_ = Vector3d::Zero();
    Vector3d gravity_ = Vector3d(0, 0, -9.81);
    
    double last_imu_time_ = -1.0;
    bool imu_initialized_ = false;

public:
    void propagate(const sensor_msgs::msg::Imu::SharedPtr msg);
};

// ---------------------------------------------------------
// CAMERA ESTIMATOR CLASS (VISION)
// ---------------------------------------------------------
class Camera {
protected:
    cv::Mat prev_image_;
    vector<cv::Point2f> prev_pts_;
    vector<cv::Point3f> points_3d_; 
    
    cv::Mat K_ = (cv::Mat_<double>(3, 3) << 1380.0, 0, 960.0, 0, 1380.0, 540.0, 0, 0, 1.0);
    
    cv::Mat R_abs_ = cv::Mat::eye(3, 3, CV_64F);
    cv::Mat t_abs_ = cv::Mat::zeros(3, 1, CV_64F);
    
    bool camera_initialized_ = false;

public:
    bool processFrame(const sensor_msgs::msg::Image::SharedPtr msg);

    Eigen::Vector3d getCamPosition();
    Eigen::Quaterniond getCamOrientation();
};

// ---------------------------------------------------------
// VIO FUSION CLASS
// ---------------------------------------------------------
class ViroVIO : public rclcpp::Node, public IMU, public Camera {
public:
    explicit ViroVIO(const rclcpp::NodeOptions & options);

private:
    rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
    rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr camera_sub_;
    rclcpp::Publisher<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr pose_pub_;
    std::mutex state_mutex_;

    void publishPose(const Eigen::Vector3d& pos, const Eigen::Quaterniond& orient);
    void imuCallback(const sensor_msgs::msg::Imu::SharedPtr msg);
    void cameraCallback(const sensor_msgs::msg::Image::SharedPtr msg);
    void fuseData();
};

} // namespace viro_nav

#endif // VIRO_LOCALIZATION__VIRO_VIO_HPP_
