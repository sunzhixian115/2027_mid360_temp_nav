cmake_minimum_required(VERSION 3.10)
project(pb_rl_pursuit_controller)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-O3 -Wall -Wextra)
endif()

find_package(ament_cmake_auto REQUIRED)
ament_auto_find_build_dependencies()

ament_auto_add_library(${PROJECT_NAME} SHARED
  src/rl_pursuit_controller.cpp
)

pluginlib_export_plugin_description_file(nav2_core pb_rl_pursuit_controller.xml)

ament_auto_package(
  INSTALL_TO_SHARE
  models
)
