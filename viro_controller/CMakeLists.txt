cmake_minimum_required(VERSION 3.8)
project(viro_controller LANGUAGES CXX)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Og -Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake_auto REQUIRED)
find_package(Ceres REQUIRED)

ament_auto_find_build_dependencies()

include_directories(${CERES_INCLUDE_DIRS})

ament_auto_add_library(${PROJECT_NAME} SHARED
  src/viro_controller_node.cpp
  src/controller_core.cpp
  src/controller_smoother.cpp
)

target_link_libraries(${PROJECT_NAME} ${CERES_LIBRARIES})

add_executable(viro_controller_node src/viro_controller_node_main.cpp)
target_link_libraries(viro_controller_node viro_controller)
ament_target_dependencies(viro_controller_node rclcpp nav_msgs geometry_msgs viro_nav_msgs tf2 tf2_geometry_msgs)
install(TARGETS viro_controller_node DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY config launch
  DESTINATION share/${PROJECT_NAME}
)

add_executable(viro_controller_test src/test.cpp)
ament_target_dependencies(viro_controller_test rclcpp nav_msgs geometry_msgs)
install(TARGETS viro_controller_test DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_auto_package(USE_SCOPED_HEADER_INSTALL_DIR)
