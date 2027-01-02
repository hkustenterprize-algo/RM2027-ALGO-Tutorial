cmake_minimum_required(VERSION 3.16)
project(ballistic_lead_and_offset)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

find_package(Eigen3 REQUIRED)

add_executable(ballistic_task src/ballistic_task.cpp)
target_link_libraries(ballistic_task PRIVATE Eigen3::Eigen)

add_executable(ballistic_answer src/answer.cpp)
target_link_libraries(ballistic_answer PRIVATE Eigen3::Eigen)
