cmake_minimum_required(VERSION 3.16)
project(trad_detector)

# 查找系统安装的 OpenCV（仅依赖 OpenCV，不依赖 OpenVINO 或任何神经网络库）
find_package(OpenCV REQUIRED)

# 传统视觉装甲板检测完整例程
add_executable(trad_detector
    src/main.cpp
    src/armor_detector.cpp
)
target_compile_features(trad_detector PRIVATE cxx_std_17)
target_include_directories(trad_detector PRIVATE include ${OpenCV_INCLUDE_DIRS})
target_link_libraries(trad_detector PRIVATE ${OpenCV_LIBS})
