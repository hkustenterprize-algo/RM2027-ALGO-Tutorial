cmake_minimum_required(VERSION 3.8)
project(hello_urdf_pkg)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake_auto REQUIRED)
ament_auto_find_build_dependencies(REQUIRED rclcpp sensor_msgs tf2 tf2_ros)

ament_auto_add_executable(hello_urdf_joint_publisher src/joint_state_publisher.cpp)

install(FILES mini_sentry.urdf mini_sentry_visual.urdf
  DESTINATION share/${PROJECT_NAME}/urdf
)

ament_auto_package(INSTALL_TO_SHARE launch rviz)
