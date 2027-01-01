cmake_minimum_required(VERSION 3.8)
project(sentry_bt_demo)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav2_msgs REQUIRED)
find_package(behaviortree_cpp REQUIRED)

add_executable(sentry_bt_node src/sentry_bt_node.cpp)
target_compile_features(sentry_bt_node PUBLIC cxx_std_17)
ament_target_dependencies(sentry_bt_node
  rclcpp
  rclcpp_action
  std_msgs
  geometry_msgs
  nav2_msgs
  behaviortree_cpp
)

install(TARGETS sentry_bt_node
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY launch config rviz scripts
  DESTINATION share/${PROJECT_NAME}
)

install(FILES sentry_bt.xml
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
