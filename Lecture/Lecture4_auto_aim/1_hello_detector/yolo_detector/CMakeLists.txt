cmake_minimum_required(VERSION 3.16)
project(yolo_detector)

# 1. 查找 OpenCV（图像读取、缩放、NMS 与可视化）
find_package(OpenCV REQUIRED COMPONENTS core imgproc highgui videoio dnn)

# 2. 查找 OpenVINO Runtime（模型读取、图级预处理与 CPU 推理加速）
file(GLOB _openvino_candidates
    "$ENV{HOME}/.local/opt/rm-tutorial-openvino-*/openvino/cmake"
    "/opt/intel/openvino*/runtime/cmake"
)
list(APPEND CMAKE_PREFIX_PATH ${_openvino_candidates})
find_package(OpenVINO REQUIRED COMPONENTS Runtime)

# 3. 神经网络装甲板检测完整例程
add_executable(yolo_detector
    src/main.cpp
    src/yolo_detector.cpp
)
target_compile_features(yolo_detector PRIVATE cxx_std_17)
target_include_directories(yolo_detector PRIVATE include ${OpenCV_INCLUDE_DIRS})
target_link_libraries(yolo_detector PRIVATE ${OpenCV_LIBS} openvino::runtime)
