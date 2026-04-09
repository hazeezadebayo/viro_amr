cmake_minimum_required(VERSION 3.8)
project(viro_fake_lidar)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)

# --- Executables ---

# Main Ray-casting Node
add_executable(viro_fake_lidar_node src/viro_fake_lidar_node.cpp)
target_include_directories(viro_fake_lidar_node PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_compile_features(viro_fake_lidar_node PUBLIC cxx_std_17)

ament_target_dependencies(
  viro_fake_lidar_node
  "rclcpp"
  "sensor_msgs"
  "nav_msgs"
  "tf2"
  "tf2_ros"
  "tf2_geometry_msgs"
)

# Test Subscriber Utility
add_executable(fake_lidar_tester src/test.cpp)
ament_target_dependencies(
  fake_lidar_tester
  "rclcpp"
  "sensor_msgs"
)

# --- Installation ---

install(TARGETS 
  viro_fake_lidar_node
  fake_lidar_tester
  DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY launch
  DESTINATION share/${PROJECT_NAME})

ament_package()
