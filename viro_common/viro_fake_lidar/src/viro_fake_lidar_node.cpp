#include <chrono>
#include <cmath>
#include <limits>
#include <memory>
#include <string>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "tf2_ros/transform_listener.h"
#include "tf2_ros/buffer.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "tf2/utils.h"

using namespace std::chrono_literals;

class ViroFakeLidarNode : public rclcpp::Node
{
public:
  ViroFakeLidarNode() : Node("viro_fake_lidar_node")
  {
    // Declare Parameters
    this->declare_parameter("min_range", 0.12);
    this->declare_parameter("max_range", 3.5);
    this->declare_parameter("min_angle", 0.0);       // radians
    this->declare_parameter("max_angle", 2.0 * M_PI); // 360 degrees
    this->declare_parameter("sample_count", 360);
    this->declare_parameter("sampling_frequency", 10.0);
    this->declare_parameter("map_topic", "/map");
    this->declare_parameter("frame_id", "base_scan");
    this->declare_parameter("occupied_threshold", 50);

    // Initialize TF
    tf_buffer_ = std::make_unique<tf2_ros::Buffer>(this->get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

    // Subscriptions & Publishers
    std::string map_topic = this->get_parameter("map_topic").as_string();
    map_sub_ = this->create_subscription<nav_msgs::msg::OccupancyGrid>(
      map_topic, rclcpp::QoS(rclcpp::KeepLast(1)).transient_local(),
      std::bind(&ViroFakeLidarNode::mapCallback, this, std::placeholders::_1));

    laser_scan_pub_ = this->create_publisher<sensor_msgs::msg::LaserScan>("scan", 10);

    double freq = this->get_parameter("sampling_frequency").as_double();
    timer_ = this->create_wall_timer(
      std::chrono::milliseconds(static_cast<int>(1000.0 / freq)),
      std::bind(&ViroFakeLidarNode::timerCallback, this));

    RCLCPP_INFO(this->get_logger(), "Viro Fake Lidar Node initialized.");
  }

private:
  void mapCallback(const nav_msgs::msg::OccupancyGrid::SharedPtr msg)
  {
    latest_map_ = msg;
    RCLCPP_INFO_ONCE(this->get_logger(), "Map received. Ray-casting enabled.");
  }

  void timerCallback()
  {
    auto scan_msg = sensor_msgs::msg::LaserScan();
    
    double min_angle = this->get_parameter("min_angle").as_double();
    double max_angle = this->get_parameter("max_angle").as_double();
    int sample_count = this->get_parameter("sample_count").as_int();
    double min_range = this->get_parameter("min_range").as_double();
    double max_range = this->get_parameter("max_range").as_double();
    std::string frame_id = this->get_parameter("frame_id").as_string();

    scan_msg.header.stamp = this->now();
    scan_msg.header.frame_id = frame_id;
    scan_msg.angle_min = min_angle;
    scan_msg.angle_max = max_angle;
    scan_msg.angle_increment = (max_angle - min_angle) / static_cast<double>(sample_count - 1);
    scan_msg.range_min = min_range;
    scan_msg.range_max = max_range;
    scan_msg.ranges.assign(sample_count, max_range);
    scan_msg.intensities.assign(sample_count, 0.0);

    if (latest_map_) {
      geometry_msgs::msg::TransformStamped transform;
      try {
        // Find where the laser is on the map
        transform = tf_buffer_->lookupTransform(latest_map_->header.frame_id, frame_id, tf2::TimePointZero);
      } catch (tf2::TransformException & ex) {
        RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 1000, "TF Lookup failed: %s", ex.what());
        laser_scan_pub_->publish(scan_msg);
        return;
      }

      double robot_x = transform.transform.translation.x;
      double robot_y = transform.transform.translation.y;
      double robot_yaw = tf2::getYaw(transform.transform.rotation);

      double res = latest_map_->info.resolution;
      double origin_x = latest_map_->info.origin.position.x;
      double origin_y = latest_map_->info.origin.position.y;
      int width = latest_map_->info.width;
      int height = latest_map_->info.height;
      int occ_thresh = this->get_parameter("occupied_threshold").as_int();

      for (int i = 0; i < sample_count; ++i) {
        double beam_angle = robot_yaw + min_angle + i * scan_msg.angle_increment;
        double cos_a = std::cos(beam_angle);
        double sin_a = std::sin(beam_angle);

        // Ray casting step
        for (double r = min_range; r < max_range; r += res * 0.5) {
          double px = robot_x + r * cos_a;
          double py = robot_y + r * sin_a;

          int mx = static_cast<int>((px - origin_x) / res);
          int my = static_cast<int>((py - origin_y) / res);

          if (mx < 0 || mx >= width || my < 0 || my >= height) {
            break; // Out of map
          }

          int index = my * width + mx;
          if (latest_map_->data[index] >= occ_thresh) {
            scan_msg.ranges[i] = r;
            scan_msg.intensities[i] = 1.0;
            break;
          }
        }
      }
    }

    laser_scan_pub_->publish(scan_msg);
  }

  // ROS 2 objects
  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr map_sub_;
  rclcpp::Publisher<sensor_msgs::msg::LaserScan>::SharedPtr laser_scan_pub_;
  rclcpp::TimerBase::SharedPtr timer_;

  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  nav_msgs::msg::OccupancyGrid::SharedPtr latest_map_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<ViroFakeLidarNode>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
