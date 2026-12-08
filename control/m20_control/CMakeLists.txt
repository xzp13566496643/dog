cmake_minimum_required(VERSION 3.8)
project(m20_control)

find_package(ament_cmake REQUIRED)
find_package(controller_interface REQUIRED)
find_package(drdds REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(hardware_interface REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(realtime_tools REQUIRED)
find_package(std_msgs REQUIRED)

add_library(m20_hybrid_pd_controller SHARED
  src/m20_hybrid_pd_controller.cpp
)
target_include_directories(m20_hybrid_pd_controller PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
ament_target_dependencies(m20_hybrid_pd_controller
  controller_interface
  drdds
  hardware_interface
  pluginlib
  rclcpp
  rclcpp_lifecycle
  realtime_tools
)
pluginlib_export_plugin_description_file(controller_interface m20_control_plugins.xml)

add_executable(m20_keyboard_teleop
  src/m20_keyboard_teleop.cpp
)
ament_target_dependencies(m20_keyboard_teleop
  geometry_msgs
  rclcpp
  std_msgs
)

install(TARGETS m20_hybrid_pd_controller
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(TARGETS m20_keyboard_teleop
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY config launch urdf
  DESTINATION share/${PROJECT_NAME}
  PATTERN "__pycache__" EXCLUDE
  PATTERN "*.pyc" EXCLUDE
)

install(DIRECTORY include/
  DESTINATION include
)

install(PROGRAMS
  scripts/initial_joint_command.py
  scripts/m20_rl_gazebo_bridge.py
  scripts/prepare_rl_control.py
  scripts/unpause_when_ready.py
  scripts/wheel_velocity_bridge.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_export_include_directories(include)
ament_export_dependencies(
  controller_interface
  drdds
  geometry_msgs
  hardware_interface
  pluginlib
  rclcpp
  rclcpp_lifecycle
  realtime_tools
  std_msgs
)
ament_package()
