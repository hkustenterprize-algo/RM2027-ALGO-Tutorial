cmake_minimum_required(VERSION 3.10)
project(aim_hw2)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(OpenCV REQUIRED COMPONENTS core imgproc calib3d objdetect)

include_directories(
  include
  ${EIGEN3_INCLUDE_DIRS}
  ${OpenCV_INCLUDE_DIRS}
)

set(AIM_HW2_DEPS
  rclcpp
  geometry_msgs
  visualization_msgs
  sensor_msgs
  tf2
  tf2_ros
  tf2_geometry_msgs
)

add_executable(sim_publisher_node src/sim_publisher_node.cpp)
target_link_libraries(sim_publisher_node Eigen3::Eigen ${OpenCV_LIBS})
ament_target_dependencies(sim_publisher_node ${AIM_HW2_DEPS})

add_executable(auto_aim_node src/auto_aim_node.cpp)
target_link_libraries(auto_aim_node Eigen3::Eigen ${OpenCV_LIBS})
ament_target_dependencies(auto_aim_node ${AIM_HW2_DEPS})

install(TARGETS sim_publisher_node auto_aim_node
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY launch rviz urdf
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
