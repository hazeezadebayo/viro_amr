cmake_minimum_required(VERSION 3.8)
project(viro_localization)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake_auto REQUIRED)
find_package(OpenCV REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(Eigen3 REQUIRED)

ament_auto_find_build_dependencies()

# MCL Library
add_library(viro_mcl_lib SHARED
  src/mcl/likelihoodField.cpp
  src/mcl/mcl.cpp
  src/mcl/motionModel.cpp
  src/mcl/observationModel.cpp
  src/mcl/resampling.cpp
  src/viro_mcl.cpp
)
target_include_directories(viro_mcl_lib PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
ament_target_dependencies(viro_mcl_lib rclcpp rclcpp_components sensor_msgs nav_msgs geometry_msgs nav2_msgs nav2_util viro_nav_msgs viro_map_server std_srvs visualization_msgs tf2 tf2_ros tf2_geometry_msgs)

# VIO Library
add_library(viro_vio_lib SHARED
  src/viro_vio.cpp
)
target_include_directories(viro_vio_lib PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
ament_target_dependencies(viro_vio_lib rclcpp rclcpp_components sensor_msgs geometry_msgs nav_msgs cv_bridge)
target_link_libraries(viro_vio_lib ${OpenCV_LIBRARIES} Eigen3::Eigen)

# ScanMatching Library (Component)
add_library(viro_scanmatching_lib SHARED
  src/viro_scanmatching.cpp
)
target_include_directories(viro_scanmatching_lib PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(viro_scanmatching_lib ${OpenCV_LIBRARIES} Eigen3::Eigen)
ament_target_dependencies(viro_scanmatching_lib rclcpp rclcpp_components sensor_msgs geometry_msgs nav_msgs tf2 tf2_geometry_msgs)

# Standalone Executables
add_executable(viro_mcl_node src/viro_mcl_main.cpp)
target_link_libraries(viro_mcl_node viro_mcl_lib)
install(TARGETS viro_mcl_node DESTINATION lib/${PROJECT_NAME})

add_executable(viro_vio_node src/viro_vio_main.cpp)
target_link_libraries(viro_vio_node viro_vio_lib)
install(TARGETS viro_vio_node DESTINATION lib/${PROJECT_NAME})

add_executable(viro_scanmatching_node src/viro_scanmatching_main.cpp)
target_link_libraries(viro_scanmatching_node viro_scanmatching_lib)
install(TARGETS viro_scanmatching_node DESTINATION lib/${PROJECT_NAME})

# Register components
rclcpp_components_register_nodes(viro_mcl_lib "viro_nav::ViroMCL")
rclcpp_components_register_nodes(viro_vio_lib "viro_nav::ViroVIO")
rclcpp_components_register_nodes(viro_scanmatching_lib "viro_nav::ViroScanMatching")

install(TARGETS viro_mcl_lib viro_vio_lib viro_scanmatching_lib
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(DIRECTORY config launch
  DESTINATION share/${PROJECT_NAME}
)

add_executable(viro_localization_test src/test.cpp)
ament_target_dependencies(viro_localization_test rclcpp sensor_msgs nav_msgs geometry_msgs viro_nav_msgs)
install(TARGETS viro_localization_test DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_auto_package(USE_SCOPED_HEADER_INSTALL_DIR)
