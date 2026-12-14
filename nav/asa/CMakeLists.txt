# 把 ASA 原生 A* 与网格几何编成共享库，并安装 Python 实现、配置和许可证。
cmake_minimum_required(VERSION 3.16)
project(m20_asa LANGUAGES CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
find_package(ament_cmake REQUIRED)
find_package(OpenMP REQUIRED)
add_library(astar SHARED global_planner/astar.cpp)
set_target_properties(astar PROPERTIES PREFIX "")
set(local_window terrain_variants/local_window)
add_library(raster SHARED ${local_window}/raster.cpp ${local_window}/native_bvh.cpp
  ${local_window}/native_nav.cpp ${local_window}/stair_filter.cpp)
set_target_properties(raster PROPERTIES PREFIX "")
target_link_libraries(raster PRIVATE OpenMP::OpenMP_CXX)
target_compile_options(astar PRIVATE -O3 -Wall -Wextra)
target_compile_options(raster PRIVATE -O3 -Wall -Wextra -ffp-contract=off)
install(TARGETS astar LIBRARY DESTINATION share/${PROJECT_NAME}/global_planner)
install(TARGETS raster LIBRARY DESTINATION share/${PROJECT_NAME}/${local_window})
install(DIRECTORY global_planner DESTINATION share/${PROJECT_NAME}
  PATTERN "__pycache__" EXCLUDE PATTERN "*.so" EXCLUDE)
install(DIRECTORY ${local_window} DESTINATION share/${PROJECT_NAME}/terrain_variants
  PATTERN "__pycache__" EXCLUDE PATTERN "*.so" EXCLUDE)
install(FILES LICENSE THIRD_PARTY_NOTICES.md DESTINATION share/${PROJECT_NAME})
ament_package()
