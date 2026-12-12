cmake_minimum_required(VERSION 3.16)
project(hello_solver)

find_package(OpenCV REQUIRED COMPONENTS core imgproc highgui videoio dnn calib3d)
find_package(OpenVINO REQUIRED COMPONENTS Runtime)

# 复用上一节的检测器，再学习使用关键点求解位姿
add_executable(pnp_video src/pnp_video.cpp ../1_hello_opencv/src/armor_detector.cpp)
target_compile_features(pnp_video PRIVATE cxx_std_17)
target_include_directories(pnp_video PRIVATE ../1_hello_opencv/src ${OpenCV_INCLUDE_DIRS})
target_link_libraries(pnp_video ${OpenCV_LIBS} openvino::runtime)
