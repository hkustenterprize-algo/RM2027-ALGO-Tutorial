cmake_minimum_required(VERSION 3.8)
project(sentry_sim_pkg)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sentry_sim_interfaces REQUIRED)

include_directories(include)

foreach(node command_simulator sentry_controller sentry_monitor custom_command_simulator custom_sentry_controller)
  add_executable(${node} src/${node}.cpp)
  ament_target_dependencies(${node} rclcpp std_msgs sentry_sim_interfaces)
  install(TARGETS ${node} DESTINATION lib/${PROJECT_NAME})
endforeach()

# bonus 1
add_library(sentry_components SHARED src/command_simulator_component.cpp src/sentry_controller_component.cpp)
ament_target_dependencies(sentry_components rclcpp rclcpp_components std_msgs)
rclcpp_components_register_nodes(sentry_components
  "RM2027::CommandSimulatorComponent"
  "RM2027::SentryControllerComponent")
install(TARGETS sentry_components DESTINATION lib)

install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME})

ament_package()
