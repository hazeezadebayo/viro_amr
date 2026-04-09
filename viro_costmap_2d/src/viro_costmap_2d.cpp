
#include "viro_costmap_2d/viro_costmap_2d.hpp"

#include <nav2_util/robot_utils.hpp>

#include <tf2/utils.h>

#include <algorithm>

namespace viro_nav
{

ViroCostMap2D::ViroCostMap2D(const rclcpp::NodeOptions & options) : Node("viro_costmap_2d", options)
{
  get_map_ = false;
  get_scan_ = false;
  get_lidar_pose_ = false;

  getParam();
  initTf();
  initPublisher();
  initServiceServer();
  initServiceClient();

  // Async initialization loop
  auto timer_callback = [this]() {
    if (!get_map_) {
      getMap();
    }
    
    if (get_map_) {
      // Check for TF before starting subscriptions/timers to avoid error spam
      try {
        geometry_msgs::msg::TransformStamped transform = 
          tf_buffer_->lookupTransform(map_frame_, robot_frame_, tf2::TimePointZero);
        
        initSubscription();
        initTimer();
        RCLCPP_INFO(this->get_logger(), "Costmap initialized with Map and TF.");
        init_timer_->cancel();
      } catch (const tf2::TransformException & ex) {
        RCLCPP_INFO_THROTTLE(this->get_logger(), *get_clock(), 1000, 
          "Waiting for transform %s -> %s...", map_frame_.c_str(), robot_frame_.c_str());
      }
    }
  };
  init_timer_ = this->create_wall_timer(std::chrono::milliseconds(600), timer_callback);
}

void ViroCostMap2D::getParam()
{
  this->declare_parameter("obstacle_layer.inflation_radius", 0.1);
  this->declare_parameter("obstacle_layer.obstacle_range", 2.5);
  this->declare_parameter("inflation_layer.inflation_radius", 0.5);
  this->declare_parameter("publish_global_costmap_hz", 1.0);
  this->declare_parameter("map_frame", "map");
  this->declare_parameter("robot_frame", "base_footprint");

  this->get_parameter("obstacle_layer.inflation_radius", params_.obstacle_layer.inflation_radius);
  this->get_parameter("obstacle_layer.obstacle_range", params_.obstacle_layer.obstacle_range);
  this->get_parameter("inflation_layer.inflation_radius", params_.inflation_layer.inflation_radius);
  this->get_parameter("publish_global_costmap_hz", params_.publish_global_costmap_hz);
  this->get_parameter("map_frame", map_frame_);
  this->get_parameter("robot_frame", robot_frame_);

  this->declare_parameter("rolling_window", true);
  this->declare_parameter("local_width", 5.0);
  this->declare_parameter("local_height", 5.0);
  this->declare_parameter("publish_local_costmap_hz", 10.0);

  this->get_parameter("rolling_window", params_.rolling_window);
  this->get_parameter("local_width", params_.local_width);
  this->get_parameter("local_height", params_.local_height);
  this->get_parameter("publish_local_costmap_hz", params_.publish_local_costmap_hz);

  inflation_layer_inflation_radius_ = this->params_.inflation_layer.inflation_radius;
  obstacle_layer_inflation_radius_ = this->params_.obstacle_layer.inflation_radius;
  obstacle_layer_obstacle_range_ = this->params_.obstacle_layer.obstacle_range;
  publish_costmap_2d_ms_ = 1 / this->params_.publish_global_costmap_hz * 1000.;
}

void ViroCostMap2D::initTf()
{
  tf_buffer_.reset();
  tf_buffer_ = std::make_shared<tf2_ros::Buffer>(get_clock());
  // tf_buffer_->setUsingDedicatedThread(true);
  tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);
}

void ViroCostMap2D::initPublisher()
{
  static_layer_pub_ = this->create_publisher<nav_msgs::msg::OccupancyGrid>(
    "static_layer", rclcpp::QoS(rclcpp::KeepLast(1)).transient_local().reliable());
  inflation_layer_pub_ = this->create_publisher<nav_msgs::msg::OccupancyGrid>(
    "inflation_layer", rclcpp::QoS(rclcpp::KeepLast(1)).transient_local().reliable());
  obstacle_layer_pub_ = this->create_publisher<nav_msgs::msg::OccupancyGrid>(
    "obstacle_layer", rclcpp::QoS(rclcpp::KeepLast(1)).transient_local().reliable());

  costmap_2d_pub_ = this->create_publisher<nav_msgs::msg::OccupancyGrid>(
    "/global_costmap/costmap", rclcpp::QoS(rclcpp::KeepLast(1)).transient_local().reliable());
  local_costmap_pub_ = this->create_publisher<nav_msgs::msg::OccupancyGrid>(
    "/local_costmap/costmap", rclcpp::QoS(rclcpp::KeepLast(1)).transient_local().reliable());
}

void ViroCostMap2D::initSubscription()
{
  auto scan_callback = [this](const sensor_msgs::msg::LaserScan::ConstSharedPtr msg) {
    scan_ = *msg;
    get_scan_ = true;
  };

  scan_sub_ = this->create_subscription<sensor_msgs::msg::LaserScan>(
    "scan", rclcpp::SensorDataQoS(), scan_callback);
}

void ViroCostMap2D::initServiceServer()
{
  auto get_costmap_2d =
    [this](
      const std::shared_ptr<rmw_request_id_t> request_header,
      [[maybe_unused]] const std::shared_ptr<viro_nav_msgs::srv::GetCostMap2D_Request> request,
      std::shared_ptr<viro_nav_msgs::srv::GetCostMap2D_Response> response) -> void {
    (void)request_header;

    createCostMap2DLayers(map_); // Re-create base layers

    if (get_map_ && get_scan_ && get_lidar_pose_ && costmap_2d_layers_.find("obstacle_layer") != costmap_2d_layers_.end()) {
      response->costmap_2d = *costmap_2d_layers_["obstacle_layer"];
    } else if (costmap_2d_layers_.find("inflation_layer") != costmap_2d_layers_.end()) {
      response->costmap_2d = *costmap_2d_layers_["inflation_layer"];
    } else {
      response->costmap_2d = map_;
    }
    response->success = true;
    response->message = "Called /get_costmap_2d. Send map done.";
  };
  get_costmap_2d_srv_ =
    create_service<viro_nav_msgs::srv::GetCostMap2D>("get_costmap_2d", get_costmap_2d);

  auto publish_costmap_2d =
    [this](
      const std::shared_ptr<rmw_request_id_t> request_header,
      [[maybe_unused]] const std::shared_ptr<std_srvs::srv::Trigger_Request> request,
      std::shared_ptr<std_srvs::srv::Trigger_Response> response) -> void {
    (void)request_header;

    createCostMap2DLayers(map_);
    publishCostMap2DLayers(costmap_2d_layers_);

    response->success = true;
    response->message = "Called /publish_costmap_2d. Send map done.";
  };
  publish_map_srv_ =
    create_service<std_srvs::srv::Trigger>("publish_costmap_2d", publish_costmap_2d);
}

void ViroCostMap2D::initServiceClient()
{
  get_map_srv_client_ = this->create_client<viro_nav_msgs::srv::GetMap>("get_map");
}

void ViroCostMap2D::initTimer()
{
  using namespace std::chrono_literals;

  create_obstacle_layer_timer_ = this->create_wall_timer(
    std::chrono::milliseconds{publish_costmap_2d_ms_},
    std::bind(&ViroCostMap2D::createObstacleLayer, this));

  if (params_.rolling_window) {
    uint32_t local_ms = 1 / params_.publish_local_costmap_hz * 1000.;
    create_local_costmap_timer_ = this->create_wall_timer(
      std::chrono::milliseconds{local_ms},
      std::bind(&ViroCostMap2D::createLocalCostmap, this));
  }
}

void ViroCostMap2D::getMap()
{
  RCLCPP_INFO(this->get_logger(), "getMap: Checking client...");
  if (!get_map_srv_client_) {
    RCLCPP_ERROR(this->get_logger(), "get_map_srv_client_ is NULL!");
    return;
  }
  RCLCPP_INFO(this->get_logger(), "getMap: Waiting for service...");
  if (!get_map_srv_client_->wait_for_service(std::chrono::milliseconds(100))) {
    RCLCPP_INFO(this->get_logger(), "getMap: Service not ready.");
    return;
  }
  RCLCPP_INFO(this->get_logger(), "getMap: Creating request...");
  auto request = std::make_shared<viro_nav_msgs::srv::GetMap::Request>();
  RCLCPP_INFO(this->get_logger(), "getMap: Sending async request...");
  using ServiceResponseFuture = rclcpp::Client<viro_nav_msgs::srv::GetMap>::SharedFuture;

  auto response_received_callback = [this](ServiceResponseFuture future) {
    auto result = future.get();
    if (!result) return;
    map_ = result->map;
    get_map_ = true;

    createCostMap2DLayers(map_);
    publishCostMap2DLayers(costmap_2d_layers_);
  };
  auto future_result = get_map_srv_client_->async_send_request(request, response_received_callback);
}

void ViroCostMap2D::createCostMap2DLayers(const nav_msgs::msg::OccupancyGrid & map)
{
  costmap_2d_layers_["static_layer"] =
    std::make_unique<nav_msgs::msg::OccupancyGrid>(createStaticLayer(map));
  costmap_2d_layers_["inflation_layer"] =
    std::make_unique<nav_msgs::msg::OccupancyGrid>(createInflationLayer(map));
}

nav_msgs::msg::OccupancyGrid ViroCostMap2D::createStaticLayer(
  const nav_msgs::msg::OccupancyGrid & map)
{
  return map;
};

nav_msgs::msg::OccupancyGrid ViroCostMap2D::createInflationLayer(
  const nav_msgs::msg::OccupancyGrid & map)
{
  auto inflation_layer = map;

  for (uint32_t map_y = 0; map_y < inflation_layer.info.height; map_y++) {
    for (uint32_t map_x = 0; map_x < inflation_layer.info.width; map_x++)
      if (inflation_layer.data[map_y * inflation_layer.info.width + map_x] == 100) {
        calculateInflation(inflation_layer, inflation_layer_inflation_radius_, map_x, map_y);
      }
  }

  return inflation_layer;
};

void ViroCostMap2D::createObstacleLayer()
{
  if (costmap_2d_layers_["inflation_layer"]) {
    costmap_2d_layers_["obstacle_layer"] =
      std::make_unique<nav_msgs::msg::OccupancyGrid>(*costmap_2d_layers_["inflation_layer"]);

    try {
      if (get_map_ && get_scan_) {
        RCLCPP_INFO_ONCE(this->get_logger(), "Starting obstacle layer processing...");
        auto lidar_pose = getMapFrameRobotPose();
        if (get_lidar_pose_) {
          RCLCPP_INFO_ONCE(this->get_logger(), "Got Lidar Pose, calculating hits...");
          auto hists_xy = calculateHitPoint(scan_, lidar_pose);

        for (const auto & hit_xy : hists_xy) {
          // clang-format off
            costmap_2d_layers_
              ["obstacle_layer"]->data[hit_xy.second * map_.info.width + hit_xy.first]
                = 100;
          // clang-format on

          calculateInflation(
            *costmap_2d_layers_["obstacle_layer"], obstacle_layer_inflation_radius_, hit_xy.first,
            hit_xy.second);
        }
        costmap_2d_layers_["master_layer"] =
          std::make_unique<nav_msgs::msg::OccupancyGrid>(*costmap_2d_layers_["obstacle_layer"]);

        costmap_2d_layers_["obstacle_layer"]->header.stamp = rclcpp::Time();
        obstacle_layer_pub_->publish(*costmap_2d_layers_["obstacle_layer"]);

        costmap_2d_layers_["master_layer"]->header.stamp = rclcpp::Time();
        costmap_2d_pub_->publish(*costmap_2d_layers_["master_layer"]);
        }
      } else {
        // Fallback: publish inflation layer as master layer if scan/pose is not available
        costmap_2d_layers_["master_layer"] =
          std::make_unique<nav_msgs::msg::OccupancyGrid>(*costmap_2d_layers_["inflation_layer"]);
        costmap_2d_layers_["master_layer"]->header.stamp = rclcpp::Time();
        costmap_2d_pub_->publish(*costmap_2d_layers_["master_layer"]);
      }
    } catch (const tf2::TransformException & ex) {
       RCLCPP_WARN_THROTTLE(this->get_logger(), *get_clock(), 5000, "TF failure in obstacle layer: %s", ex.what());
    }
  }
}

void ViroCostMap2D::createLocalCostmap()
{
  if (!get_map_ || !get_scan_) return;

  try {
    auto robot_pose = getMapFrameRobotPose();
    if (!get_lidar_pose_) return;

    // 1. Initialize Local Costmap
    nav_msgs::msg::OccupancyGrid local_map;
    local_map.header.frame_id = map_frame_;
    local_map.header.stamp = get_clock()->now();
    local_map.info.resolution = map_.info.resolution;
    local_map.info.width = static_cast<uint32_t>(params_.local_width / map_.info.resolution);
    local_map.info.height = static_cast<uint32_t>(params_.local_height / map_.info.resolution);

    // 2. Align origin to global grid to avoid aliasing
    double origin_x = robot_pose.pose.position.x - params_.local_width / 2.0;
    double origin_y = robot_pose.pose.position.y - params_.local_height / 2.0;
    
    int32_t gx_origin = static_cast<int32_t>(std::floor((origin_x - map_.info.origin.position.x) / map_.info.resolution));
    int32_t gy_origin = static_cast<int32_t>(std::floor((origin_y - map_.info.origin.position.y) / map_.info.resolution));

    local_map.info.origin.position.x = map_.info.origin.position.x + gx_origin * map_.info.resolution;
    local_map.info.origin.position.y = map_.info.origin.position.y + gy_origin * map_.info.resolution;
    local_map.info.origin.position.z = 0.0;
    local_map.info.origin.orientation.w = 1.0;

    local_map.data.resize(local_map.info.width * local_map.info.height, 0);

    // 3. Extract Static Layer into local window
    for (uint32_t ly = 0; ly < local_map.info.height; ly++) {
      for (uint32_t lx = 0; lx < local_map.info.width; lx++) {
        int32_t gx = gx_origin + static_cast<int32_t>(lx);
        int32_t gy = gy_origin + static_cast<int32_t>(ly);
        
        if (gx >= 0 && gx < static_cast<int32_t>(map_.info.width) &&
            gy >= 0 && gy < static_cast<int32_t>(map_.info.height)) {
          local_map.data[ly * local_map.info.width + lx] = map_.data[gy * map_.info.width + gx];
        } else {
          local_map.data[ly * local_map.info.width + lx] = -1; // Unknown
        }
      }
    }

    // 4. Integrate Sensor Hits
    auto hits_xy = calculateHitPoint(scan_, robot_pose); 
    for (const auto & hit : hits_xy) {
      int32_t lx = static_cast<int32_t>(hit.first) - gx_origin;
      int32_t ly = static_cast<int32_t>(hit.second) - gy_origin;
      
      if (lx >= 0 && lx < static_cast<int32_t>(local_map.info.width) &&
          ly >= 0 && ly < static_cast<int32_t>(local_map.info.height)) {
        local_map.data[ly * local_map.info.width + lx] = 100;
        
        // 5. Inflate around hit (Localized Inflation)
        calculateInflation(local_map, obstacle_layer_inflation_radius_, lx, ly);
      }
    }
    
    local_costmap_pub_->publish(local_map);

  } catch (const tf2::TransformException & ex) {
    RCLCPP_WARN_THROTTLE(this->get_logger(), *get_clock(), 5000, "TF failure in local costmap: %s", ex.what());
  }
}

std::vector<std::pair<uint32_t, uint32_t>> ViroCostMap2D::calculateHitPoint(
  sensor_msgs::msg::LaserScan scan, geometry_msgs::msg::PoseStamped lidar_pose)
{
  std::vector<std::pair<uint32_t, uint32_t>> hits_xy;
  
  if (map_.info.resolution <= 0.0) return hits_xy;

  double scan_angle_increment = scan.angle_min;
  for (unsigned int i = 0; i < scan.ranges.size(); ++i) {
    float scan_range = scan.ranges[i];
    scan_angle_increment = scan.angle_min + i * scan.angle_increment;
    if (
      std::isinf(scan_range) || std::isnan(scan_range) ||
      scan_range > obstacle_layer_obstacle_range_)
      continue;

    auto hit_x = lidar_pose.pose.position.x +
                 scan_range * cos(tf2::getYaw(lidar_pose.pose.orientation) + scan_angle_increment);

    auto hit_y = lidar_pose.pose.position.y +
                 scan_range * sin(tf2::getYaw(lidar_pose.pose.orientation) + scan_angle_increment);

    int32_t gx = static_cast<int32_t>((hit_x - map_.info.origin.position.x) / map_.info.resolution);
    int32_t gy = static_cast<int32_t>((hit_y - map_.info.origin.position.y) / map_.info.resolution);

    if (gx >= 0 && gx < static_cast<int32_t>(map_.info.width) &&
        gy >= 0 && gy < static_cast<int32_t>(map_.info.height)) {
      hits_xy.push_back(std::make_pair(static_cast<uint32_t>(gx), static_cast<uint32_t>(gy)));
    }
  }

  return hits_xy;
}

geometry_msgs::msg::PoseStamped ViroCostMap2D::getMapFrameRobotPose()
{
  geometry_msgs::msg::PoseStamped lidar_pose;
  try {
    geometry_msgs::msg::TransformStamped transform = 
      tf_buffer_->lookupTransform(map_frame_, robot_frame_, tf2::TimePointZero);
    
    lidar_pose.header = transform.header;
    lidar_pose.pose.position.x = transform.transform.translation.x;
    lidar_pose.pose.position.y = transform.transform.translation.y;
    lidar_pose.pose.position.z = transform.transform.translation.z;
    lidar_pose.pose.orientation = transform.transform.rotation;
    get_lidar_pose_ = true;
  } catch (const tf2::TransformException & ex) {
    get_lidar_pose_ = false;
  }

  return lidar_pose;
}

void ViroCostMap2D::calculateInflation(
  nav_msgs::msg::OccupancyGrid & map, const double & inflation_radius, const uint32_t & map_x,
  const uint32_t & map_y)
{
  // Use int32_t for intermediate calculations to handle negative offsets without underflow
  int32_t inf_r = static_cast<int32_t>(std::ceil(inflation_radius));
  int32_t x_center = static_cast<int32_t>(map_x);
  int32_t y_center = static_cast<int32_t>(map_y);
  int32_t width = static_cast<int32_t>(map.info.width);
  int32_t height = static_cast<int32_t>(map.info.height);

  // Define search window with bounds checking
  int32_t sub_map_x_start = std::max(0, x_center - inf_r);
  int32_t sub_map_y_start = std::max(0, y_center - inf_r);
  int32_t sub_map_x_end = std::min(width, x_center + inf_r + 1);
  int32_t sub_map_y_end = std::min(height, y_center + inf_r + 1);

  for (int32_t y = sub_map_y_start; y < sub_map_y_end; y++) {
    for (int32_t x = sub_map_x_start; x < sub_map_x_end; x++) {
      double dist = std::hypot(x - x_center, y - y_center);
      if (dist < inflation_radius) {
        uint32_t index = static_cast<uint32_t>(y * width + x);
        
        // Final safety check before access
        if (index >= map.data.size()) continue;

        int8_t cost = static_cast<int8_t>(normalizeCost(
          calculateCost(0., inflation_radius),
          calculateCost(dist, inflation_radius)));

        if (cost > map.data[index]) {
          map.data[index] = cost;
        }
      }
    }
  }
  // RCLCPP_INFO(this->get_logger(), "Inflation done for point.");
}

double ViroCostMap2D::calculateCost(double stochastic_variable, double inflation_radius)
{
  double sigma = inflation_radius / 3.;
  double cost = 1. / std::sqrt(2. * M_PI * sigma * sigma) *
                std::exp(-stochastic_variable * stochastic_variable / (2. * sigma * sigma));
  return cost;
}

double ViroCostMap2D::normalizeCost(double max_pdf, double pdf) { return (pdf / max_pdf) * 100.; }

void ViroCostMap2D::publishCostMap2DLayers(
  std::map<std::string, nav_msgs::msg::OccupancyGrid::UniquePtr> & costmap_2d_layers)
{
  if (!costmap_2d_layers["static_layer"] || !costmap_2d_layers["inflation_layer"]) return;

  costmap_2d_layers["static_layer"]->header.stamp = rclcpp::Time();
  costmap_2d_layers["inflation_layer"]->header.stamp = rclcpp::Time();

  static_layer_pub_->publish(*costmap_2d_layers["static_layer"]);
  inflation_layer_pub_->publish(*costmap_2d_layers["inflation_layer"]);

  if (get_map_ && get_scan_ && get_lidar_pose_ && costmap_2d_layers["obstacle_layer"]) {
    costmap_2d_layers["obstacle_layer"]->header.stamp = rclcpp::Time();
    obstacle_layer_pub_->publish(*costmap_2d_layers["obstacle_layer"]);
    
    auto master_layer = *costmap_2d_layers["obstacle_layer"];
    master_layer.header.stamp = rclcpp::Time();
    costmap_2d_pub_->publish(master_layer);
  } else {
    auto master_layer = *costmap_2d_layers["inflation_layer"];
    master_layer.header.stamp = rclcpp::Time();
    costmap_2d_pub_->publish(master_layer);
  }
}

}  // namespace viro_nav

#include "rclcpp_components/register_node_macro.hpp"

RCLCPP_COMPONENTS_REGISTER_NODE(viro_nav::ViroCostMap2D)
