#pragma once

#include <string>

#include <opencv2/core/mat.hpp>

namespace hik_camera
{

// 相机初始化配置参数
struct HikCameraConfig
{
  int camera_index = 0;         // SDK 枚举到的相机序号（从 0 开始）
  double exposure_us = 5000.0;  // 曝光时间（微秒）；<= 0 表示沿用相机内部当前设置
  double gain = 8.0;            // 模拟增益（dB）；< 0 表示沿用相机内部当前设置
  int timeout_ms = 500;         // 单帧取图超时时间（毫秒）
};

// 封装海康 MVS SDK 的工业相机驱动类：
// 对外隐藏设备枚举、句柄管理、缓冲区归还与 Bayer 转 BGR 等底层细节，
// 调用方只需 open() -> read(frame) 即可直接拿到标准 BGR8 彩色图。
class HikCamera
{
public:
  explicit HikCamera(const HikCameraConfig & config = {});
  ~HikCamera();

  // 相机句柄属于独占硬件资源，禁止拷贝（符合 RAII 原则）
  HikCamera(const HikCamera &) = delete;
  HikCamera & operator=(const HikCamera &) = delete;

  // 初始化 SDK、打开指定序号的相机、配置曝光/增益并开始连续取流
  bool open();

  // 停止取流、关闭设备并释放 SDK 资源（可重复安全调用）
  void close();

  // 当前相机是否处于正常取流状态
  bool isOpened() const { return grabbing_; }

  // 阻塞读取一帧图像，并自动转换为 OpenCV 标准 BGR8 格式写入 bgr_frame
  bool read(cv::Mat & bgr_frame);

  // 获取最近一次失败时的错误说明
  const std::string & lastError() const { return last_error_; }

private:
  HikCameraConfig config_;
  void * handle_ = nullptr;
  bool sdk_initialized_ = false;
  bool device_opened_ = false;
  bool grabbing_ = false;
  std::string last_error_;
};

}  // namespace hik_camera
