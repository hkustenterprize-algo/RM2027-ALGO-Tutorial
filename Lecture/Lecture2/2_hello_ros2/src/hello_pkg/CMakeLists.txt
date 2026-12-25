cmake_minimum_required(VERSION 3.8)
project(hello_pkg)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
# uncomment the following section in order to fill in
# further dependencies manually.
# find_package(<dependency> REQUIRED)
# 找到rclcpp包（ROS 2 C++客户端库），我们需要这个包来创建节点
find_package(rclcpp REQUIRED)
# 声明我们要构建的目标（可执行文件）并指定源文件
add_executable(hello_node src/hello_node.cpp)
# 指定可执行文件的依赖库
ament_target_dependencies(hello_node rclcpp)
# 安装可执行文件到ros2约定的目录，只有在这个目录才能被ros2指令（如ros2 run）找到
install(TARGETS hello_node DESTINATION lib/${PROJECT_NAME})

ament_package()
