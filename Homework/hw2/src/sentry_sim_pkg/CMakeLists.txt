cmake_minimum_required(VERSION 3.20)
project(sentry_sim_pkg)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake_auto REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
ament_auto_find_build_dependencies()

include_directories(include)

# ament_auto_add_executable(command_simulator src/command_simulator.cpp)

# ament_auto_add_executable(sentry_controller src/sentry_controller.cpp)

ament_auto_add_executable(sentry_monitor src/sentry_monitor.cpp)

# ament_auto_add_executable(custom_command_simulator src/custom_command_simulator.cpp)
# ament_auto_add_executable(custom_sentry_controller src/custom_sentry_controller.cpp)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # the following line skips the linter which checks for copyrights
  # comment the line when a copyright and license is added to all source files
  set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # comment the line when this package is in a git repo and when
  # a copyright and license is added to all source files
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()
find_package(rclcpp_components REQUIRED)

ament_auto_add_library(sentry_sim_components SHARED
  src/custom_command_simulator.cpp
  src/custom_sentry_controller.cpp
  src/command_simulator_component.cpp
  src/sentry_controller_component.cpp)

rclcpp_components_register_nodes(sentry_sim_components
  "RM2027::CommandSimulatorComponent")
rclcpp_components_register_nodes(sentry_sim_components
  "RM2027::SentryControllerComponent")
ament_auto_package(INSTALL_TO_SHARE config launch)