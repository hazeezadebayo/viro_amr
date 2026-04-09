cmake_minimum_required(VERSION 3.8)
project(viro_nav_server)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Og -Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake_auto REQUIRED)

ament_auto_find_build_dependencies()

ament_auto_add_library(${PROJECT_NAME} SHARED
  src/viro_nav_node.cpp
)

target_link_libraries(${PROJECT_NAME})

add_executable(viro_nav_server_node src/viro_nav_node_main.cpp)
target_link_libraries(viro_nav_server_node viro_nav_server)
ament_target_dependencies(viro_nav_server_node rclcpp nav_msgs geometry_msgs viro_nav_msgs nav2_msgs)
install(TARGETS viro_nav_server_node DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY config launch
  DESTINATION share/${PROJECT_NAME}
)

add_executable(viro_nav_server_test src/test.cpp)
ament_target_dependencies(viro_nav_server_test rclcpp geometry_msgs viro_nav_msgs)
install(TARGETS viro_nav_server_test DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_auto_package(USE_SCOPED_HEADER_INSTALL_DIR)
