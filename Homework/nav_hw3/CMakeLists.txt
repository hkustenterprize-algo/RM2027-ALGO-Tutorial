cmake_minimum_required(VERSION 3.10)
project(nav_hw3_mpc_controller)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(nav2_msgs REQUIRED)
find_package(nav2_core REQUIRED)
find_package(nav2_util REQUIRED)
find_package(nav2_costmap_2d REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(pluginlib REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(osqp_vendor REQUIRED)

add_executable(simulation_node src/simulation_node.cpp)
ament_target_dependencies(simulation_node
  rclcpp
  rclcpp_action
  nav2_msgs
  geometry_msgs
  nav_msgs
  visualization_msgs
  tf2_ros
)
target_link_libraries(simulation_node Eigen3::Eigen)

add_library(nav_hw3_mpc_controller SHARED
  src/nav_hw3_mpc_controller.cpp
  src/mpc_solver.cpp
)
target_include_directories(nav_hw3_mpc_controller PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
ament_target_dependencies(nav_hw3_mpc_controller
  rclcpp
  nav2_core
  nav2_util
  nav2_costmap_2d
  geometry_msgs
  nav_msgs
  tf2
  tf2_ros
  tf2_geometry_msgs
  pluginlib
)
target_link_libraries(nav_hw3_mpc_controller
  Eigen3::Eigen
  osqp::osqp
)

pluginlib_export_plugin_description_file(nav2_core nav_hw3_mpc_controller.xml)

install(TARGETS simulation_node nav_hw3_mpc_controller
  RUNTIME DESTINATION lib/${PROJECT_NAME}
  LIBRARY DESTINATION lib
  ARCHIVE DESTINATION lib
)

install(DIRECTORY launch config rviz
  DESTINATION share/${PROJECT_NAME}
)

install(FILES nav_hw3_mpc_controller.xml
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
