cmake_minimum_required(VERSION 3.16)
project(ky123_rviz_reset)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_AUTOMOC ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rviz_common REQUIRED)
find_package(pluginlib REQUIRED)
find_package(slam_toolbox REQUIRED)
find_package(Qt6 REQUIRED COMPONENTS Widgets)

add_library(${PROJECT_NAME} SHARED
  src/reset_panel.cpp
  include/ky123_rviz_reset/reset_panel.hpp
)
target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(${PROJECT_NAME} PUBLIC
  rclcpp::rclcpp
  rviz_common::rviz_common
  pluginlib::pluginlib
  slam_toolbox::slam_toolbox__rosidl_typesupport_cpp
  Qt6::Widgets
)

pluginlib_export_plugin_description_file(rviz_common plugins.xml)

install(TARGETS ${PROJECT_NAME}
  LIBRARY DESTINATION lib
)
install(DIRECTORY include/
  DESTINATION include
)

ament_package()
