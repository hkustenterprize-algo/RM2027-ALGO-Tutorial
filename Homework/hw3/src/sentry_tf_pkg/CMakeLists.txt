cmake_minimum_required(VERSION 3.8)
project(sentry_tf_pkg)

set(CMAKE_EXPORT_COMPILE_COMMANDS on)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake_auto REQUIRED)
find_package(Eigen3 REQUIRED)
ament_auto_find_build_dependencies()

# 已提供的模拟视觉节点（无需修改）
ament_auto_add_executable(fake_vision_detector src/fake_vision_detector.cpp)
target_link_libraries(fake_vision_detector Eigen3::Eigen)


# ==================== TODO: 添加你自己的节点 ====================
# 写好 sentry_motion_node 和 armor_localizer 后，取消下方注释即可（ament_cmake_auto 会自动链接 ROS 依赖并安装）：
#
ament_auto_add_executable(sentry_motion_node src/sentry_motion_node.cpp)
target_link_libraries(sentry_motion_node Eigen3::Eigen)
#
ament_auto_add_executable(armor_localizer src/armor_localizer.cpp)
target_link_libraries(armor_localizer Eigen3::Eigen)

ament_auto_add_executable(gimbal_tracker src/gimbal_tracker.cpp)
target_link_libraries(gimbal_tracker Eigen3::Eigen)

ament_auto_package(
  USE_SCOPED_HEADER_INSTALL_DIR
  INSTALL_TO_SHARE urdf config launch rviz
)
