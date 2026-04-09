cmake_minimum_required(VERSION 3.8)
project(viro_launch)

find_package(ament_cmake_auto REQUIRED)

install(DIRECTORY config/external/ DESTINATION share/${PROJECT_NAME}/config/external)
install(DIRECTORY scripts/ DESTINATION share/${PROJECT_NAME}/scripts)

ament_auto_package(
  INSTALL_TO_SHARE
  config
  launch
  maps
  sh
  worlds
)
