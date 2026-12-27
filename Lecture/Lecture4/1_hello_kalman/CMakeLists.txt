cmake_minimum_required(VERSION 3.10)
project(hello_kalman)

find_package(Eigen3 REQUIRED)
include_directories(${EIGEN3_INCLUDE_DIR} include)

add_executable(kf_task src/kf_task.cpp)
add_executable(kf_answer src/answer.cpp)
