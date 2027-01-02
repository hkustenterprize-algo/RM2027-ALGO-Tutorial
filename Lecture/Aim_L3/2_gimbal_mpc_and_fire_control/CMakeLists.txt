cmake_minimum_required(VERSION 3.16)
project(gimbal_mpc_and_fire_control)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

find_package(Eigen3 REQUIRED)

# 随工程自带的 TinyMPC 静态库（与队内 RM2027-RV / sp_vision_25 接口一致，零额外环境配置）
add_library(tinympc STATIC
  third_party/tinympc/admm.cpp
  third_party/tinympc/tiny_api.cpp
  third_party/tinympc/rho_benchmark.cpp
)
target_include_directories(tinympc PUBLIC third_party)
target_link_libraries(tinympc PUBLIC Eigen3::Eigen)

add_executable(planner_task src/planner_task.cpp)
target_link_libraries(planner_task PRIVATE tinympc Eigen3::Eigen)

add_executable(planner_answer src/answer.cpp)
target_link_libraries(planner_answer PRIVATE tinympc Eigen3::Eigen)
