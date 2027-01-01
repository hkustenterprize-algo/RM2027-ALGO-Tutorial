cmake_minimum_required(VERSION 3.16)
project(hello_solver)

find_package(OpenCV REQUIRED COMPONENTS core imgproc highgui videoio dnn calib3d)

file(GLOB _openvino_candidates
    "$ENV{HOME}/.local/opt/rm-tutorial-openvino-*/openvino/cmake"
    "/opt/intel/openvino*/runtime/cmake"
)
list(APPEND CMAKE_PREFIX_PATH ${_openvino_candidates})
find_package(OpenVINO REQUIRED COMPONENTS Runtime)

# 课堂练习目标：学生按 src/pnp_solver.cpp 中的 Task 01 ~ Task 05 逐步补全
add_executable(pnp_solver
    src/pnp_solver.cpp
    ../../Aim_L1/2_hello_detector/yolo_detector/src/yolo_detector.cpp
)
target_compile_features(pnp_solver PRIVATE cxx_std_17)
target_include_directories(pnp_solver PRIVATE
    ../../Aim_L1/2_hello_detector/yolo_detector/include
    ${OpenCV_INCLUDE_DIRS}
)
target_link_libraries(pnp_solver ${OpenCV_LIBS} openvino::runtime)

# 参考答案目标：用于对照验证最终运行效果
add_executable(pnp_answer
    src/answer.cpp
    ../../Aim_L1/2_hello_detector/yolo_detector/src/yolo_detector.cpp
)
target_compile_features(pnp_answer PRIVATE cxx_std_17)
target_include_directories(pnp_answer PRIVATE
    ../../Aim_L1/2_hello_detector/yolo_detector/include
    ${OpenCV_INCLUDE_DIRS}
)
target_link_libraries(pnp_answer ${OpenCV_LIBS} openvino::runtime)
