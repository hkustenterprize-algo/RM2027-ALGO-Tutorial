cmake_minimum_required(VERSION 3.10)
project(hw6_localization)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(PCL REQUIRED COMPONENTS common io)
find_package(Eigen3 REQUIRED)
find_package(Boost REQUIRED)
find_package(small_gicp REQUIRED)

include_directories(
  include
  include/IKFoM/IKFoM_toolkit
  ${PCL_INCLUDE_DIRS}
  ${EIGEN3_INCLUDE_DIRS}
  ${Boost_INCLUDE_DIRS}
)
add_definitions(${PCL_DEFINITIONS})

add_library(map_utils STATIC src/map_utils.cpp)
target_link_libraries(map_utils Eigen3::Eigen ${PCL_LIBRARIES})
set_target_properties(map_utils PROPERTIES POSITION_INDEPENDENT_CODE ON)

add_executable(simulation_node src/simulation_node.cpp)
target_link_libraries(simulation_node map_utils Eigen3::Eigen ${PCL_LIBRARIES})
ament_target_dependencies(simulation_node
  rclcpp
  sensor_msgs
  nav_msgs
  visualization_msgs
  ament_index_cpp
  pcl_conversions
)

add_executable(localization_node src/localization_node.cpp)
target_link_libraries(localization_node map_utils small_gicp::small_gicp Eigen3::Eigen ${PCL_LIBRARIES})
ament_target_dependencies(localization_node
  rclcpp
  sensor_msgs
  geometry_msgs
  tf2_ros
  ament_index_cpp
  pcl_conversions
)

add_executable(odometry_node src/odometry_node.cpp)
target_link_libraries(odometry_node map_utils small_gicp::small_gicp Eigen3::Eigen ${PCL_LIBRARIES})
ament_target_dependencies(odometry_node
  rclcpp
  sensor_msgs
  nav_msgs
  geometry_msgs
  tf2_ros
  ament_index_cpp
  pcl_conversions
)

install(TARGETS simulation_node localization_node odometry_node
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY launch rviz map config
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
