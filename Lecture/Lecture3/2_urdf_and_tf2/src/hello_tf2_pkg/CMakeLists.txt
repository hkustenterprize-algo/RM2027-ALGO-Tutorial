cmake_minimum_required(VERSION 3.8)
project(hello_tf2_pkg)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake_auto REQUIRED)
ament_auto_find_build_dependencies()

ament_auto_add_executable(hello_tf2_broadcaster src/tf2_broadcaster.cpp)
ament_auto_add_executable(hello_tf2_listener src/tf2_listener.cpp)

ament_auto_package(
  USE_SCOPED_HEADER_INSTALL_DIR
  INSTALL_TO_SHARE launch rviz)