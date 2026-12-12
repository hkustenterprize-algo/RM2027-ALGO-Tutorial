#include <exception>
#include <memory>

#include "camera.hpp"
#include "opencv2/highgui.hpp"
#include "opencv2/imgproc.hpp"
#include "rclcpp/rclcpp.hpp"

namespace hik_camera
{
// 一个 ROS 2 节点同时负责读相机和显示图像，不通过话题传递图像
class CameraNode : public rclcpp::Node
{
public:
  CameraNode() : Node("hik_camera")
  {
    // 声明 camera_index 参数并打开相机，默认选择 SDK 枚举到的第 0 台
    // 运行时可用 --ros-args -p camera_index:=1 选择其他相机
    camera_.open(declare_parameter<int64_t>("camera_index", 0));
    RCLCPP_INFO(get_logger(), "Camera opened");
  }

  ~CameraNode() override
  {
    // 只关闭本节点创建过的窗口；相机资源由 camera_ 的析构函数释放
    if (window_open_) {
      try {
        cv::destroyWindow("Hik Camera");
      } catch (const cv::Exception & error) {
        RCLCPP_ERROR(get_logger(), "Could not close OpenCV window: %s", error.what());
      }
    }
  }

  void capture()
  {
    try {
      // 1. 借用一帧；image 直接引用 SDK 缓冲区，不会复制原始像素
      // 下一次 read() 会归还该帧，因此不要把 image 留到下一次采集后使用
      cv::Mat image = camera_.read();

      // 2. 选择 OpenCV 颜色转换方式；Bayer 原始图要去马赛克才能显示为彩色；
      // RGB 需要交换通道顺序；Mono 和 BGR 可以直接显示
      // conversion 为 -1 表示本帧不需要转换
      int conversion = -1;
      switch (camera_.format()) {
        case PixelFormat::BayerRG8: conversion = cv::COLOR_BayerRGGB2BGR; break;
        case PixelFormat::BayerBG8: conversion = cv::COLOR_BayerBGGR2BGR; break;
        case PixelFormat::BayerGR8: conversion = cv::COLOR_BayerGRBG2BGR; break;
        case PixelFormat::BayerGB8: conversion = cv::COLOR_BayerGBRG2BGR; break;
        case PixelFormat::RGB8: conversion = cv::COLOR_RGB2BGR; break;
        case PixelFormat::Mono8:
        case PixelFormat::BGR8: break;
      }

      // 3. 首次取到图像时打印尺寸；颜色转换会生成 BGR 图像，不属于零拷贝
      RCLCPP_INFO_ONCE(get_logger(), "First frame: %d x %d", image.cols, image.rows);
      if (conversion >= 0) {
        cv::cvtColor(image, bgr_, conversion);
        cv::imshow("Hik Camera", bgr_);
      } else {
        cv::imshow("Hik Camera", image);
      }
      
      window_open_ = true;
      // 处理窗口事件并刷新图像；1 是等待毫秒数，不是相机帧率设置
      cv::waitKey(1);
    } catch (const std::exception & error) {
      // 取帧或显示失败时输出错误；5 秒内相同位置最多打印一次
      // ROS 已关闭时不再报告取帧错误
      if (rclcpp::ok()) {
        RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 5000, "%s", error.what());
      }
    }
  }

private:
  Camera camera_;
  // 转换结果放在 bgr_ 中，后续尺寸一致时 OpenCV 可以复用其内存
  cv::Mat bgr_;
  bool window_open_ = false;
};
}  // namespace hik_camera

int main(int argc, char ** argv)
{
  // 初始化 ROS，创建节点和单线程执行器
  rclcpp::init(argc, argv);
  int exit_code = 0;
  try {
    std::shared_ptr<hik_camera::CameraNode> node = std::make_shared<hik_camera::CameraNode>();
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(node);
    while (rclcpp::ok()) {
      // 依次采集和显示一帧，再处理等待中的 ROS 回调
      // read() 会等待相机图像，实际帧率也受相机和显示处理速度影响
      node->capture();
      if (rclcpp::ok()) {
        executor.spin_some();
      }
    }
    executor.remove_node(node);
  } catch (const std::exception & error) {
    // 例如相机不存在或被其他程序占用时，输出错误并以非零状态退出
    RCLCPP_ERROR(rclcpp::get_logger("hik_camera"), "%s", error.what());
    exit_code = 1;
  }
  // 节点离开作用域后关闭窗口和相机，最后结束 ROS
  rclcpp::shutdown();
  return exit_code;
}
