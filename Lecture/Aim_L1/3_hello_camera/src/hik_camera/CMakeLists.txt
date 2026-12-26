cmake_minimum_required(VERSION 3.16)
project(hik_camera)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(OpenCV REQUIRED COMPONENTS core imgproc highgui)

# 自动查找本机安装的海康 MVS SDK 头文件与对应 CPU 架构的动态库
find_path(MVS_INCLUDE_DIR MvCameraControl.h PATHS /opt/MVS/include)
find_library(MVS_LIBRARY MvCameraControl
  PATHS
    /opt/MVS/lib/${CMAKE_SYSTEM_PROCESSOR}
    /opt/MVS/lib/aarch64
    /opt/MVS/lib/64
)
if(NOT MVS_INCLUDE_DIR OR NOT MVS_LIBRARY)
  message(FATAL_ERROR
    "未找到海康 MVS SDK（/opt/MVS），请先按照文档 4.3.3 安装对应架构的 MVS 软件包")
endif()

# 编译相机驱动封装 + ROS 2 相机节点
add_executable(hik_camera_node
  src/hik_camera.cpp
  src/camera_node.cpp
)
target_compile_features(hik_camera_node PRIVATE cxx_std_17)
target_include_directories(hik_camera_node PRIVATE
  include
  ${MVS_INCLUDE_DIR}
  ${OpenCV_INCLUDE_DIRS}
)
target_link_libraries(hik_camera_node
  ${MVS_LIBRARY}
  ${OpenCV_LIBS}
)
ament_target_dependencies(hik_camera_node
  rclcpp
  sensor_msgs
)

# 写入 RPATH，确保 ros2 run / ros2 launch 运行时能直接找到 MVS 动态库
get_filename_component(MVS_LIBRARY_DIR "${MVS_LIBRARY}" DIRECTORY)
set_target_properties(hik_camera_node PROPERTIES
  BUILD_RPATH "${MVS_LIBRARY_DIR}"
  INSTALL_RPATH "${MVS_LIBRARY_DIR}"
)

install(TARGETS hik_camera_node
  DESTINATION lib/${PROJECT_NAME}
)
install(DIRECTORY config launch
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
