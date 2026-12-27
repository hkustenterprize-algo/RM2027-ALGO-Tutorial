cmake_minimum_required(VERSION 3.16)
project(hello_kalman)

find_package(Eigen3 REQUIRED)

# 课堂练习目标：学生按 src/kf_task.cpp 中的 Task 01 ~ Task 04 逐步补全
add_executable(kf_task
    src/kf_task.cpp
)
target_compile_features(kf_task PRIVATE cxx_std_17)
target_include_directories(kf_task PRIVATE include)
target_link_libraries(kf_task PRIVATE Eigen3::Eigen)

# 参考答案目标：用于对照验证与现场调参演示
add_executable(kf_answer
    src/answer.cpp
)
target_compile_features(kf_answer PRIVATE cxx_std_17)
target_include_directories(kf_answer PRIVATE include)
target_link_libraries(kf_answer PRIVATE Eigen3::Eigen)
