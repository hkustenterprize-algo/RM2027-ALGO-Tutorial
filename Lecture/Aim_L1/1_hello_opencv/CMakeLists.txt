cmake_minimum_required(VERSION 3.16)

project(PART3_OPENCV)

# 告诉 CMake 我们需要 OpenCV，找不到会直接报错
find_package(OpenCV REQUIRED)
include_directories(${OpenCV_INCLUDE_DIRS})

# ex1：Hello OpenCV —— 读取并显示图片
add_executable(read_and_show read_and_show.cpp)
target_link_libraries(read_and_show ${OpenCV_LIBS})

# ex2：图像就是 Mat 类的对象
add_executable(draw_circle draw_circle.cpp)
target_link_libraries(draw_circle ${OpenCV_LIBS})