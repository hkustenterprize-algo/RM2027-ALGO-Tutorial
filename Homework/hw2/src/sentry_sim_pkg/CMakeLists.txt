cmake_minimum_required(VERSION 3.8)
project(sentry_sim_pkg)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(std_msgs REQUIRED)

add_library(sentry_components SHARED
  src/command_simulator.cpp
  src/command_simulator_component.cpp
  src/sentry_controller.cpp
  src/sentry_controller_component.cpp
)
target_include_directories(sentry_components PUBLIC include)
ament_target_dependencies(sentry_components rclcpp rclcpp_components std_msgs)
rclcpp_components_register_nodes(sentry_components
  "RM2027::CommandSimulatorComponent"
  "RM2027::SentryControllerComponent"
)

foreach(node command_simulator sentry_controller)
  add_executable(${node} src/${node}_main.cpp)
  target_link_libraries(${node} sentry_components)
  ament_target_dependencies(${node} rclcpp std_msgs)
endforeach()

add_executable(sentry_monitor src/sentry_monitor.cpp)
target_include_directories(sentry_monitor PRIVATE include)
ament_target_dependencies(sentry_monitor rclcpp std_msgs)

install(TARGETS sentry_components LIBRARY DESTINATION lib)
install(TARGETS command_simulator sentry_controller sentry_monitor
  DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME})

ament_package()
