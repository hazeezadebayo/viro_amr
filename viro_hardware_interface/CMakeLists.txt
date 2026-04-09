cmake_minimum_required(VERSION 3.8)
project(viro_hardware_interface)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# Find dependencies
find_package(ament_cmake REQUIRED)
find_package(hardware_interface REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)

# Include directories
include_directories(include)

# Build the shared library
add_library(${PROJECT_NAME} SHARED
  src/viro_hardware_interface.cpp
  src/serial_communicator.cpp
)

target_include_directories(${PROJECT_NAME} PRIVATE include)
ament_target_dependencies(${PROJECT_NAME}
  rclcpp
  hardware_interface
  pluginlib
  sensor_msgs
)

# Export pluginlib file
pluginlib_export_plugin_description_file(hardware_interface resource/viro_hardware_plugin.xml)

# Install targets and plugin description
install(TARGETS ${PROJECT_NAME}
  DESTINATION lib
)

install(FILES
  resource/viro_hardware_plugin.xml
  DESTINATION share/${PROJECT_NAME}
)

install(DIRECTORY config launch urdf scripts
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
