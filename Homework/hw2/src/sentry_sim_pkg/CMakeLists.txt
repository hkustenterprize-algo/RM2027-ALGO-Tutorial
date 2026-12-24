cmake_minimum_required(VERSION 3.8)
project(sentry_sim_pkg)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(sentry_sim_interfaces REQUIRED)

add_executable(command_simulator src/command_simulator.cpp)
target_include_directories(command_simulator PRIVATE include)
ament_target_dependencies(command_simulator rclcpp std_msgs)

add_executable(sentry_controller src/sentry_controller.cpp)
target_include_directories(sentry_controller PRIVATE include)
ament_target_dependencies(sentry_controller rclcpp std_msgs)

add_executable(sentry_monitor src/sentry_monitor.cpp)
target_include_directories(sentry_monitor PRIVATE include)
ament_target_dependencies(sentry_monitor rclcpp std_msgs)

add_executable(custom_command_simulator src/command_simulator_custom.cpp)
target_include_directories(custom_command_simulator PRIVATE include)
ament_target_dependencies(custom_command_simulator rclcpp sentry_sim_interfaces)

add_executable(custom_sentry_controller src/sentry_controller_custom.cpp)
target_include_directories(custom_sentry_controller PRIVATE include)
ament_target_dependencies(custom_sentry_controller rclcpp std_msgs sentry_sim_interfaces)

add_library(sentry_components SHARED src/command_simulator_component.cpp src/sentry_controller_component.cpp)
target_include_directories(sentry_components PRIVATE include)
ament_target_dependencies(sentry_components rclcpp_components std_msgs rclcpp)
rclcpp_components_register_nodes(sentry_components "RM2027::CommandSimulatorComponent" "RM2027::SentryControllerComponent")

install(TARGETS sentry_components LIBRARY DESTINATION lib)
install(TARGETS command_simulator sentry_controller sentry_monitor DESTINATION lib/${PROJECT_NAME})
install(TARGETS custom_command_simulator custom_sentry_controller DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME})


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

ament_package()
