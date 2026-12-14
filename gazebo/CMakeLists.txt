cmake_minimum_required(VERSION 3.8)
project(m20_gazebo)

find_package(ament_cmake REQUIRED)

install(DIRECTORY launch models worlds
  DESTINATION share/${PROJECT_NAME}
  PATTERN "__pycache__" EXCLUDE
  PATTERN "*.pyc" EXCLUDE
)

install(PROGRAMS scripts/gazebo_cloud_adapter.py
  DESTINATION lib/${PROJECT_NAME} RENAME gazebo_cloud_adapter)
install(PROGRAMS scripts/generate_simple_building.py scripts/moving_obstacle.py
  DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  enable_testing()
  find_package(Python3 REQUIRED COMPONENTS Interpreter)
  add_test(NAME test_m20_self_filter
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/test_self_filter.py)
  add_test(NAME test_m20_moving_obstacle
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/test_moving_obstacle.py)
endif()

ament_package()
