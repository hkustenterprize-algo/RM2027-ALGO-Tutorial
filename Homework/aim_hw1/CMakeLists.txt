cmake_minimum_required(VERSION 3.16)
project(aim_hw1)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(OpenCV REQUIRED COMPONENTS core imgproc imgcodecs highgui videoio calib3d dnn)

file(GLOB _openvino_candidates
    "$ENV{HOME}/.local/opt/rm-tutorial-openvino-*/openvino/cmake"
    "$ENV{HOME}/.local/opt/openvino-*/runtime/cmake"
    "/opt/intel/openvino*/runtime/cmake"
)
list(APPEND CMAKE_PREFIX_PATH ${_openvino_candidates})
find_package(OpenVINO REQUIRED COMPONENTS Runtime)

# Part 1：离线棋盘格标定与高速去畸变（纯 OpenCV）
add_executable(calib_task
    src/calib_task.cpp
)
target_include_directories(calib_task PRIVATE ${OpenCV_INCLUDE_DIRS})
target_link_libraries(calib_task ${OpenCV_LIBS})

# Part 2：实时去畸变 + YOLO-Pose 粗定位 + 传统灯条角点精修
add_executable(hybrid_task
    src/hybrid_task.cpp
    ../../Lecture/Aim_L1/2_hello_detector/yolo_detector/src/yolo_detector.cpp
)
target_include_directories(hybrid_task PRIVATE
    ../../Lecture/Aim_L1/2_hello_detector/yolo_detector/include
    ${OpenCV_INCLUDE_DIRS}
)
target_link_libraries(hybrid_task ${OpenCV_LIBS} openvino::runtime)
