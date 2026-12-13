cmake_minimum_required(VERSION 3.16)
project(hello_solver)

find_package(OpenCV REQUIRED COMPONENTS core imgproc highgui videoio dnn calib3d)

file(GLOB _openvino_candidates
    "$ENV{HOME}/.local/opt/rm-tutorial-openvino-*/openvino/cmake"
    "/opt/intel/openvino*/runtime/cmake"
)
list(APPEND CMAKE_PREFIX_PATH ${_openvino_candidates})
find_package(OpenVINO REQUIRED COMPONENTS Runtime)

# 复用上一节 1_hello_detector/yolo_detector 的检测器，再学习使用关键点求解位姿
add_executable(pnp_solver
    src/pnp_solver.cpp
    ../1_hello_detector/yolo_detector/src/yolo_detector.cpp
)
target_compile_features(pnp_solver PRIVATE cxx_std_17)
target_include_directories(pnp_solver PRIVATE
    ../1_hello_detector/yolo_detector/include
    ${OpenCV_INCLUDE_DIRS}
)
target_link_libraries(pnp_solver ${OpenCV_LIBS} openvino::runtime)
