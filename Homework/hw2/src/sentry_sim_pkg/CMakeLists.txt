cmake_minimum_required(VERSION 3.8)
project(sentry_sim_pkg)

set(CMAKE_EXPORT_COMPILE_COMMANDS true)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake_auto REQUIRED)
ament_auto_find_build_dependencies()
# uncomment the following section in order to fill in
# further dependencies manually.
# find_package(<dependency> REQUIRED)

include_directories(include)

ament_auto_add_library(sentry_state SHARED src/sentry_state.cpp)

ament_auto_add_library(command_simulator_component SHARED src/command_simulator.cpp)
ament_auto_add_library(sentry_controller_component SHARED src/sentry_controller.cpp)

ament_auto_add_library(custom_command_simulator_component SHARED src/custom_command_simulator.cpp)
ament_auto_add_library(custom_sentry_controller_component SHARED src/custom_sentry_controller.cpp)

rclcpp_components_register_node(
    command_simulator_component
    PLUGIN "RM2027::CommandSimulatorComponent"
    EXECUTABLE command_simulator
)
rclcpp_components_register_node(
  sentry_controller_component
  PLUGIN "RM2027::SentryControllerComponent"
  EXECUTABLE sentry_controller
)

rclcpp_components_register_node(
    custom_command_simulator_component
    PLUGIN "RM2027::CustomCommandSimulatorComponent"
    EXECUTABLE custom_command_simulator
)
rclcpp_components_register_node(
  custom_sentry_controller_component
  PLUGIN "RM2027::CustomSentryControllerComponent"
  EXECUTABLE custom_sentry_controller
)
ament_auto_add_executable(sentry_monitor src/sentry_monitor.cpp)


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

ament_auto_package(
  USE_SCOPED_HEADER_INSTALL_DIR
  INSTALL_TO_SHARE launch config
)
