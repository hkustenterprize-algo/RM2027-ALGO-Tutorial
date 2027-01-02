cmake_minimum_required(VERSION 3.16)
project(aim_hw3)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(Eigen3 REQUIRED)

# 随作业工程自带的 TinyMPC 静态库（与队内 RM2027-RV / sp_vision_25 一致，学生零额外配置）
add_library(tinympc STATIC
  third_party/tinympc/admm.cpp
  third_party/tinympc/tiny_api.cpp
  third_party/tinympc/rho_benchmark.cpp
)
target_include_directories(tinympc PUBLIC third_party)
target_link_libraries(tinympc PUBLIC Eigen3::Eigen)

include_directories(
  include
  third_party
  ${EIGEN3_INCLUDE_DIRS}
)

set(AIM_HW3_DEPS
  rclcpp
  std_msgs
  geometry_msgs
  sensor_msgs
  visualization_msgs
  tf2
  tf2_ros
  tf2_geometry_msgs
)

add_executable(sim_arena_node src/sim_arena_node.cpp)
target_link_libraries(sim_arena_node Eigen3::Eigen)
ament_target_dependencies(sim_arena_node ${AIM_HW3_DEPS})

add_executable(aim_commander_node src/aim_commander_node.cpp)
target_link_libraries(aim_commander_node tinympc Eigen3::Eigen)
ament_target_dependencies(aim_commander_node ${AIM_HW3_DEPS})

add_executable(aim_commander_answer solution/aim_commander_answer.cpp)
target_link_libraries(aim_commander_answer tinympc Eigen3::Eigen)
ament_target_dependencies(aim_commander_answer ${AIM_HW3_DEPS})

install(TARGETS sim_arena_node aim_commander_node aim_commander_answer
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY launch rviz urdf
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
