cmake_minimum_required(VERSION 3.16)
if(POLICY CMP0144)
  cmake_policy(SET CMP0144 NEW)
  set(CMAKE_POLICY_DEFAULT_CMP0144 NEW)
endif()
project(nav1_pointcloud_registration)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

list(APPEND CMAKE_PREFIX_PATH "$ENV{HOME}/.local")

find_package(Eigen3 REQUIRED)
find_package(PCL REQUIRED COMPONENTS common io filters features search registration)
find_package(small_gicp REQUIRED)

# 1. small_gicp 高层入口（支持 --type icp|plane|gicp 与 --init-yaw <deg> 对比）
# 2. 完整 GICP 主力流程（体素降采样 + K-d 树 + 协方差估计 + small_gicp 底层接口）
foreach(target 1_icp_basic 2_gicp_pipeline)
  add_executable(${target} ${target}.cpp)
  target_link_libraries(${target} PRIVATE small_gicp::small_gicp ${PCL_LIBRARIES} Eigen3::Eigen)
  target_include_directories(${target} PRIVATE ${PCL_INCLUDE_DIRS})
endforeach()
