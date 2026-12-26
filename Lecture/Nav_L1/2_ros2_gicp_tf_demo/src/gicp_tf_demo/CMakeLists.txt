cmake_minimum_required(VERSION 3.16)
if(POLICY CMP0144)
  cmake_policy(SET CMP0144 NEW)
  set(CMAKE_POLICY_DEFAULT_CMP0144 NEW)
endif()
project(gicp_tf_demo)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

list(APPEND CMAKE_PREFIX_PATH "$ENV{HOME}/.local")

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(PCL REQUIRED COMPONENTS common io)
find_package(Eigen3 REQUIRED)
find_package(small_gicp REQUIRED)

add_executable(gicp_tf_demo_node src/gicp_tf_demo_node.cpp)
ament_target_dependencies(gicp_tf_demo_node
  rclcpp sensor_msgs geometry_msgs tf2_ros pcl_conversions
)
target_link_libraries(gicp_tf_demo_node small_gicp::small_gicp ${PCL_LIBRARIES} Eigen3::Eigen)
target_include_directories(gicp_tf_demo_node PRIVATE ${PCL_INCLUDE_DIRS})

install(TARGETS gicp_tf_demo_node DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY rviz DESTINATION share/${PROJECT_NAME})

ament_package()
