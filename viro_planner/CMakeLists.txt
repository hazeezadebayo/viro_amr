cmake_minimum_required(VERSION 3.8)
project(viro_planner)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-O3 -Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake_auto REQUIRED)
find_package(viro_nav_msgs REQUIRED)

ament_auto_find_build_dependencies()

ament_auto_add_library(${PROJECT_NAME} SHARED
  src/viro_planner_node.cpp
  src/planner_core.cpp
  src/path_smoother.cpp
  src/costmap_utils.cpp
)

target_link_libraries(${PROJECT_NAME})
ament_target_dependencies(${PROJECT_NAME} rclcpp nav_msgs geometry_msgs viro_nav_msgs)

add_executable(viro_planner_node src/viro_planner_node_main.cpp)
target_link_libraries(viro_planner_node viro_planner)
ament_target_dependencies(viro_planner_node rclcpp nav_msgs geometry_msgs viro_nav_msgs)
install(TARGETS viro_planner_node DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY config launch
  DESTINATION share/${PROJECT_NAME}
)

add_executable(viro_planner_test src/test.cpp)
target_include_directories(viro_planner_test PRIVATE include)
ament_target_dependencies(viro_planner_test rclcpp nav_msgs geometry_msgs viro_nav_msgs)
install(TARGETS viro_planner_test DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_auto_package(USE_SCOPED_HEADER_INSTALL_DIR)
