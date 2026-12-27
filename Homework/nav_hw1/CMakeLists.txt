cmake_minimum_required(VERSION 3.10)
project(nav_hw1_localization)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

find_package(ament_cmake_auto REQUIRED)
ament_auto_find_build_dependencies()

find_package(PCL REQUIRED COMPONENTS common io)
find_package(Eigen3 REQUIRED)
find_package(small_gicp REQUIRED)

include_directories(
  include
  ${PCL_INCLUDE_DIRS}
  ${EIGEN3_INCLUDE_DIRS}
)
add_definitions(${PCL_DEFINITIONS})

add_library(map_utils STATIC src/map_utils.cpp)
target_link_libraries(map_utils Eigen3::Eigen ${PCL_LIBRARIES})
set_target_properties(map_utils PROPERTIES POSITION_INDEPENDENT_CODE ON)

ament_auto_add_executable(simulation_node src/simulation_node.cpp)
target_link_libraries(simulation_node map_utils Eigen3::Eigen ${PCL_LIBRARIES})

ament_auto_add_executable(localization_node src/localization_node.cpp)
target_link_libraries(localization_node map_utils small_gicp::small_gicp Eigen3::Eigen ${PCL_LIBRARIES})

ament_auto_package(
  USE_SCOPED_HEADER_INSTALL_DIR
  INSTALL_TO_SHARE config launch rviz map
)

