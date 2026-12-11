cmake_minimum_required(VERSION 3.8) # 声明所需的最低 CMake 版本
project(hello_pkg) # 声明包名，需与 package.xml 中的名称一致

# 设置编译器警告规则
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# 查找依赖包（编译需要哪些包）
# find dependencies
find_package(ament_cmake REQUIRED)
# uncomment the following section in order to fill in
# further dependencies manually.
# find_package(<dependency> REQUIRED)

# 找到rclcpp包（ROS 2 C++客户端库），我们需要这个包来创建节点
find_package(rclcpp REQUIRED)
# 查找 std_msgs 标准消息类型包
find_package(std_msgs REQUIRED)

# 声明我们要构建的目标（可执行文件）并指定源文件
add_executable(hello_node src/hello_node.cpp)
add_executable(hi_node src/hi_node.cpp)

# 告诉编译器在哪里查找本包的头文件
target_include_directories(hello_node PRIVATE include)
target_include_directories(hi_node PRIVATE include)

# 指定可执行文件的依赖库
ament_target_dependencies(hello_node rclcpp std_msgs)
ament_target_dependencies(hi_node rclcpp std_msgs)
# 安装可执行文件到ros2约定的目录，只有在这个目录才能被ros2指令（如ros2 run）找到
install(TARGETS hello_node hi_node DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch config
  DESTINATION share/${PROJECT_NAME}
)
# 配置自动检查代码规范测试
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

# 代表包配置完成
ament_package()

#################################
# Alternative: ament_cmake auto #
#################################

# cmake_minimum_required(VERSION 3.8)
# project(hello_pkg)

# # 编译警告
# if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
#   add_compile_options(-Wall -Wextra -Wpedantic)
# endif()

# # 依赖：先找到ament_cmake_auto，其他依赖就可以直接从 package.xml读
# find_package(ament_cmake_auto REQUIRED)
# ament_auto_find_build_dependencies()

# # 头文件包含目录依然要写
# include_directories(include)

# # 构建，自动链接全部依赖项
# ament_auto_add_executable(hello_node src/hello_node.cpp)
# ament_auto_add_executable(hi_node src/hi_node.cpp)

# # 测试
# if(BUILD_TESTING)
#   find_package(ament_lint_auto REQUIRED)
#   set(ament_cmake_copyright_FOUND TRUE)
#   set(ament_cmake_cpplint_FOUND TRUE)
#   ament_lint_auto_find_test_dependencies()
# endif()

# # 安装 + 收尾（替换原来的 install + ament_package）
# ament_auto_package(
#   USE_SCOPED_HEADER_INSTALL_DIR
#   INSTALL_TO_SHARE launch config
# )