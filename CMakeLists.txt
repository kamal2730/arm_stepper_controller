cmake_minimum_required(VERSION 3.10)
project(arm_stepper_controller)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(hardware_interface REQUIRED)
find_package(pluginlib REQUIRED)
find_package(motion_sdk REQUIRED)

add_library(arm_stepper_controller SHARED
  src/arm_stepper_controller.cpp
)

target_include_directories(arm_stepper_controller PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

ament_target_dependencies(arm_stepper_controller
  rclcpp
  hardware_interface
  pluginlib
  motion_sdk
)

pluginlib_export_plugin_description_file(
  hardware_interface plugin.xml
)

ament_export_dependencies(hardware_interface)

install(
  TARGETS arm_stepper_controller
  LIBRARY DESTINATION lib
)

install(
  DIRECTORY include/
  DESTINATION include
)

install(
  FILES plugin.xml
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
