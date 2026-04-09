cmake_minimum_required(VERSION 3.8)
project(viro_v_dock)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(viro_nav_msgs REQUIRED)
find_package(yaml-cpp REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(OpenCV REQUIRED)

include_directories(include)

add_library(v_dock_icp_lib src/v_dock_icp.cpp src/v_dock_utils.cpp)
target_link_libraries(v_dock_icp_lib ${OpenCV_LIBRARIES} Eigen3::Eigen yaml-cpp)
ament_target_dependencies(v_dock_icp_lib 
  rclcpp sensor_msgs nav_msgs geometry_msgs tf2 tf2_ros tf2_geometry_msgs cv_bridge viro_nav_msgs
)

add_executable(viro_v_dock_node src/viro_v_dock_node.cpp)
target_link_libraries(viro_v_dock_node v_dock_icp_lib yaml-cpp)
ament_target_dependencies(viro_v_dock_node 
  rclcpp sensor_msgs nav_msgs geometry_msgs tf2 tf2_ros tf2_geometry_msgs cv_bridge viro_nav_msgs
)

install(TARGETS v_dock_icp_lib viro_v_dock_node
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY include/
  DESTINATION include/
)

ament_export_include_directories(include)
ament_export_libraries(v_dock_icp_lib)
ament_export_dependencies(rclcpp sensor_msgs nav_msgs geometry_msgs tf2 tf2_ros cv_bridge viro_nav_msgs)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # the following line skips the linter which checks for copyrights
  # comment the line when a copyright and license is added to all source files
  set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # comment the line when this package is in a git repo and when
  # a copyright and license is added to all source files
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
