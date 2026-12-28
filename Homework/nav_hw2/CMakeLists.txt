cmake_minimum_required(VERSION 3.10)
project(nav_hw2_navigation)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(ament_index_cpp REQUIRED)

add_executable(simulation_node src/simulation_node.cpp)
ament_target_dependencies(simulation_node
  rclcpp
  sensor_msgs
  nav_msgs
  geometry_msgs
  visualization_msgs
  tf2_ros
  ament_index_cpp
)

install(TARGETS simulation_node
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY launch rviz map config
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
