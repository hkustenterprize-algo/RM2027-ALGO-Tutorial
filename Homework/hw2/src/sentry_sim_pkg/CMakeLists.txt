cmake_minimum_required(VERSION 3.8)
project(sentry_sim_pkg)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake_auto REQUIRED)
ament_auto_find_build_dependencies()

include_directories(include)

add_library(command_simulator_component SHARED
  src/command_simulator_component.cpp)

ament_target_dependencies(command_simulator_component
  rclcpp rclcpp_components std_msgs)

rclcpp_components_register_nodes(command_simulator_component
  "RM2027::CommandSimulatorComponent")

add_library(sentry_controller_component SHARED
  src/sentry_controller_component.cpp)

ament_target_dependencies(sentry_controller_component
  rclcpp rclcpp_components std_msgs)

rclcpp_components_register_nodes(sentry_controller_component
  "RM2027::SentryControllerComponent")

install(TARGETS
  command_simulator_component
  sentry_controller_component
  DESTINATION lib)

ament_auto_add_executable(command_simulator
  src/command_simulator.cpp
  src/command_simulator_component.cpp)

ament_auto_add_executable(sentry_controller
  src/sentry_controller.cpp
  src/sentry_controller_component.cpp)

ament_auto_add_executable(sentry_monitor src/sentry_monitor.cpp)

ament_auto_add_executable(custom_command_simulator
  src/custom_command_simulator.cpp)

ament_auto_add_executable(custom_sentry_controller
  src/custom_sentry_controller.cpp)


set(AMENT_CMAKE_SYMLINK_INSTALL ON)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)

  set(ament_cmake_copyright_FOUND TRUE)

  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_auto_package(INSTALL_TO_SHARE launch config)
