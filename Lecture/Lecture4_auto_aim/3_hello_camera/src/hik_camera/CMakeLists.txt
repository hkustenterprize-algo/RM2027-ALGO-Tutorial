cmake_minimum_required(VERSION 3.8)
project(hik_camera)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
# 示例使用 OpenCV 的图像容器、颜色转换和窗口显示功能
find_package(OpenCV REQUIRED COMPONENTS core imgproc highgui)

# 查找本机安装的海康 MVS 头文件和当前 CPU 架构对应的库
find_path(MVS_INCLUDE_DIR MvCameraControl.h PATHS /opt/MVS/include)
find_library(MVS_LIBRARY MvCameraControl
  PATHS /opt/MVS/lib/${CMAKE_SYSTEM_PROCESSOR})
if(NOT MVS_INCLUDE_DIR OR NOT MVS_LIBRARY)
  message(FATAL_ERROR "Hikrobot MVS SDK not found under /opt/MVS for ${CMAKE_SYSTEM_PROCESSOR}")
endif()

# 把相机类和 ROS 节点编译为一个可执行程序，并链接 MVS 与 OpenCV
add_executable(hik_camera_node src/camera.cpp src/camera_node.cpp)
target_compile_features(hik_camera_node PRIVATE cxx_std_17)
target_include_directories(hik_camera_node PRIVATE ${MVS_INCLUDE_DIR} ${OpenCV_INCLUDE_DIRS})
target_link_libraries(hik_camera_node ${MVS_LIBRARY} ${OpenCV_LIBS})
ament_target_dependencies(hik_camera_node rclcpp)
get_filename_component(MVS_LIBRARY_DIR "${MVS_LIBRARY}" DIRECTORY)
# 设置运行时库搜索路径，帮助程序找到 MVS 共享库
set_target_properties(hik_camera_node PROPERTIES INSTALL_RPATH "${MVS_LIBRARY_DIR}")

# 安装到 ROS 2 包的可执行文件目录，供 ros2 run 找到
install(TARGETS hik_camera_node DESTINATION lib/${PROJECT_NAME})
ament_package()
