cmake_minimum_required(VERSION 3.20)
project(aim_detector_ros)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(cv_bridge REQUIRED)

find_package(OpenCV REQUIRED COMPONENTS core imgproc imgcodecs highgui videoio calib3d dnn)
list(APPEND CMAKE_PREFIX_PATH
  "/home/yuxi/.local/opt/rm-tutorial-openvino-2025.4.0-archive/openvino/cmake")
find_package(OpenVINO REQUIRED COMPONENTS Runtime)

set(YOLO_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../../../../../Lecture/Aim_L1/2_hello_detector/yolo_detector")



add_executable(aim_detector_node
  src/aim_detector_node.cpp
  ${YOLO_DIR}/src/yolo_detector.cpp
)
target_include_directories(aim_detector_node PRIVATE
  include ${YOLO_DIR}/include ${OpenCV_INCLUDE_DIRS})
target_compile_features(aim_detector_node PRIVATE cxx_std_17)
target_link_libraries(aim_detector_node
  ${OpenCV_LIBS}
  openvino::runtime
  ${rclcpp_TARGETS}
  ${sensor_msgs_TARGETS}
  ${cv_bridge_TARGETS}
)

set_target_properties(aim_detector_node PROPERTIES
  BUILD_RPATH "$ENV{HOME}/.local/opt/rm-tutorial-openvino-2025.4.0-archive/runtime/lib/intel64"
  INSTALL_RPATH "$ENV{HOME}/.local/opt/rm-tutorial-openvino-2025.4.0-archive/runtime/lib/intel64"
)


if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # the following line skips the linter which checks for copyrights
  # comment the line when a copyright and license is added to all source files
  set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # comment the line when this package is in a git repo and when
  # a copyright and license is added to all source files
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

install(TARGETS aim_detector_node
  DESTINATION lib/${PROJECT_NAME})

ament_package()
