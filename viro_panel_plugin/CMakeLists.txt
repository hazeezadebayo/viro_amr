cmake_minimum_required(VERSION 3.8)
project(viro_panel_plugin)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake_auto REQUIRED)
ament_auto_find_build_dependencies()

find_package(Qt5 REQUIRED Core Widgets)
find_package(yaml-cpp REQUIRED)
set(QT_LIBRARIES Qt5::Widgets)
set(CMAKE_AUTOMOC ON)
set(CMAKE_INCLUDE_CURRENT_DIR ON)
add_compile_definitions(QT_NO_KEYWORDS)

include_directories(include)

ament_auto_add_library(${PROJECT_NAME} SHARED
  src/viro_panel.cpp
  include/viro_panel_plugin/viro_panel.hpp
)

target_link_libraries(${PROJECT_NAME}
  ${QT_LIBRARIES}
  ${YAML_CPP_LIBRARIES}
)

pluginlib_export_plugin_description_file(rviz_common plugins/plugin_description.xml)
register_rviz_ogre_media_exports(DIRECTORIES "media")

ament_auto_package(
  USE_SCOPED_HEADER_INSTALL_DIR
  INSTALL_TO_SHARE
  icons
  media
  plugins
  config
  scripts
)
