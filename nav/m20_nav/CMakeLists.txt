cmake_minimum_required(VERSION 3.8)
project(m20_nav)

find_package(ament_cmake REQUIRED)

install(DIRECTORY launch config rviz
  DESTINATION share/${PROJECT_NAME}
  PATTERN "__pycache__" EXCLUDE
  PATTERN "*.pyc" EXCLUDE
)

install(PROGRAMS
  scripts/lightning_se2_bridge.py
  scripts/se2_cloud_bridge.py
  scripts/se2_cmd_vel_bridge.py
  scripts/se2_sim_local_planner.py
  scripts/se2_mppi_adapter.py
  scripts/se2_scan_adapter.py
  scripts/perception_status.py
  scripts/pcd_to_se2_mesh.py
  scripts/open3d_dense_reconstruction.py
  scripts/start_se2_global_planner.py
  DESTINATION lib/${PROJECT_NAME}
)

install(FILES README.md
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(Python3 REQUIRED COMPONENTS Interpreter)
  enable_testing()
  add_test(
    NAME test_lightning_se2_bridge
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/test_lightning_se2_bridge.py
  )
  add_test(
    NAME test_se2_sim_local_planner
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/test_se2_sim_local_planner.py
  )
  add_test(
    NAME test_se2_mppi_adapter
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/test_se2_mppi_adapter.py
  )
  add_test(
    NAME test_se2_scan_adapter
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/test_se2_scan_adapter.py
  )
  add_test(
    NAME test_pcd_to_se2_mesh
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/test_pcd_to_se2_mesh.py
  )
  add_test(
    NAME test_open3d_dense_reconstruction
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/test_open3d_dense_reconstruction.py
  )
endif()

ament_package()
