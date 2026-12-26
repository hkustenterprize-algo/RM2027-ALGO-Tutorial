#include <chrono>
#include <cstring>
#include <memory>
#include <string>

#include <opencv2/highgui.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>

#include "hik_camera/hik_camera.hpp"

namespace hik_camera
{

// ROS 2 相机节点：调用封装好的 HikCamera 读取图像，支持 OpenCV 预览与话题发布
class CameraNode : public rclcpp::Node
{
public:
  CameraNode() : Node("hik_camera_node")
  {
    // 1. 声明并读取 ROS 2 参数（可在 config/camera.yaml 或命令行中覆盖）
    HikCameraConfig config;
    config.camera_index = static_cast<int>(declare_parameter<int>("camera_index", 0));
    config.exposure_us = declare_parameter<double>("exposure_us", 5000.0);
    config.gain = declare_parameter<double>("gain", 8.0);
    frame_id_ = declare_parameter<std::string>("frame_id", "camera_optical_frame");
    show_image_ = declare_parameter<bool>("show_image", true);
    publish_image_ = declare_parameter<bool>("publish_image", true);

    // 2. 初始化并打开海康相机
    camera_ = std::make_unique<HikCamera>(config);
    if (!camera_->open()) {
      RCLCPP_ERROR(get_logger(), "打开相机失败: %s", camera_->lastError().c_str());
      throw std::runtime_error(camera_->lastError());
    }
    RCLCPP_INFO(
      get_logger(),
      "海康相机已打开 (index=%d, exposure=%.0f us, gain=%.1f dB)",
      config.camera_index, config.exposure_us, config.gain);

    // 3. 创建图像话题发布者（SensorDataQoS 适合高频实时图像流）
    if (publish_image_) {
      image_pub_ = create_publisher<sensor_msgs::msg::Image>(
        "image_raw", rclcpp::SensorDataQoS());
      RCLCPP_INFO(get_logger(), "正在向 /image_raw 发布图像");
    }

    if (show_image_) {
      cv::namedWindow(kWindowName, cv::WINDOW_NORMAL);
      cv::resizeWindow(kWindowName, 960, 768);
    }

    // 4. 启动定时器循环取帧（由相机自身帧率节流）
    timer_ = create_wall_timer(
      std::chrono::milliseconds(1),
      std::bind(&CameraNode::onTimer, this));
  }

  ~CameraNode() override
  {
    if (show_image_) {
      cv::destroyAllWindows();
    }
  }

private:
  static constexpr const char * kWindowName = "HikCamera - q/Esc: quit";

  void onTimer()
  {
    cv::Mat frame;
    if (!camera_->read(frame)) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 3000, "取帧失败: %s", camera_->lastError().c_str());
      return;
    }

    RCLCPP_INFO_ONCE(get_logger(), "收到首帧图像: %d x %d", frame.cols, frame.rows);

    // 发布 ROS 2 图像消息，供下游视觉识别节点订阅
    if (publish_image_ && image_pub_) {
      sensor_msgs::msg::Image msg;
      msg.header.stamp = now();
      msg.header.frame_id = frame_id_;
      msg.height = static_cast<uint32_t>(frame.rows);
      msg.width = static_cast<uint32_t>(frame.cols);
      msg.encoding = "bgr8";
      msg.is_bigendian = false;
      msg.step = static_cast<uint32_t>(frame.step);
      msg.data.resize(frame.total() * frame.elemSize());
      std::memcpy(msg.data.data(), frame.data, msg.data.size());
      image_pub_->publish(msg);
    }

    // OpenCV 实时预览窗口，按 q 或 Esc 退出节点
    if (show_image_) {
      cv::imshow(kWindowName, frame);
      int key = cv::waitKey(1);
      if (key == 'q' || key == 27) {
        rclcpp::shutdown();
      }
    }
  }

  std::unique_ptr<HikCamera> camera_;
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr image_pub_;
  rclcpp::TimerBase::SharedPtr timer_;
  std::string frame_id_;
  bool show_image_ = true;
  bool publish_image_ = true;
};

}  // namespace hik_camera

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  try {
    auto node = std::make_shared<hik_camera::CameraNode>();
    rclcpp::spin(node);
  } catch (const std::exception & e) {
    RCLCPP_ERROR(rclcpp::get_logger("hik_camera_node"), "节点退出: %s", e.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
