cmake_minimum_required(VERSION 3.16)
project(hw4_kf_mpc LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

find_package(Eigen3 REQUIRED)

# Part 1: 11M 小巴转弯 EKF
add_executable(ekf_task src/ekf_task.cpp)
target_link_libraries(ekf_task PRIVATE Eigen3::Eigen)

# Part 2: 一维小车带约束 MPC 刹停
add_executable(mpc_task src/mpc_task.cpp)
target_include_directories(mpc_task PRIVATE include)
target_link_libraries(mpc_task PRIVATE Eigen3::Eigen)

# 参考答案（发布给学生时移除 solution/ 目录也不会影响编译）
if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/solution/ekf_answer.cpp")
  add_executable(ekf_answer solution/ekf_answer.cpp)
  target_link_libraries(ekf_answer PRIVATE Eigen3::Eigen)
endif()
if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/solution/mpc_answer.cpp")
  add_executable(mpc_answer solution/mpc_answer.cpp)
  target_include_directories(mpc_answer PRIVATE include)
  target_link_libraries(mpc_answer PRIVATE Eigen3::Eigen)
endif()
