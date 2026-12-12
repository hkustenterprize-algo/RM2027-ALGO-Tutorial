cmake_minimum_required(VERSION 3.16)

project(PART3_OPENCV)

# 告诉 CMake 我们需要 OpenCV，找不到会直接报错
find_package(OpenCV REQUIRED)
include_directories(${OpenCV_INCLUDE_DIRS})

# ex1：Hello OpenCV —— 读取并显示图片
add_executable(read_and_show src/read_and_show.cpp)
target_link_libraries(read_and_show ${OpenCV_LIBS})

# ex2：图像就是 Mat 类的对象
add_executable(draw_circle src/draw_circle.cpp)
target_link_libraries(draw_circle ${OpenCV_LIBS})

# ex3：使用 OpenVINO 运行装甲板 YOLOv5，未安装时不影响前两个例程
find_package(OpenVINO QUIET COMPONENTS Runtime)
if(OpenVINO_FOUND)
    add_executable(yolov5_video src/yolo_detect/yolov5_video.cpp src/yolo/detect/armor_detector.cpp)
    target_compile_features(yolov5_video PRIVATE cxx_std_17)
    target_link_libraries(yolov5_video ${OpenCV_LIBS} openvino::runtime)
else()
    message(WARNING "未找到 OpenVINO，跳过 yolov5_video 例程")
endif()
