cmake_minimum_required(VERSION 3.16)
project(robot_model_tracker)

find_package(Eigen3 REQUIRED)
find_package(OpenCV REQUIRED)

# 课堂练习目标：学生按 src/tracker_task.cpp 中的 Task 01 ~ Task 03 逐步补全
add_executable(tracker_task
    src/tracker_task.cpp
)
target_compile_features(tracker_task PRIVATE cxx_std_17)
target_include_directories(tracker_task PRIVATE include ${OpenCV_INCLUDE_DIRS})
target_link_libraries(tracker_task PRIVATE Eigen3::Eigen ${OpenCV_LIBS})

# 参考答案目标：用于对照验证完整 13 维整车 EKF 效果
add_executable(tracker_answer
    src/answer.cpp
)
target_compile_features(tracker_answer PRIVATE cxx_std_17)
target_include_directories(tracker_answer PRIVATE include ${OpenCV_INCLUDE_DIRS})
target_link_libraries(tracker_answer PRIVATE Eigen3::Eigen ${OpenCV_LIBS})
