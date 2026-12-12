#pragma once

#include <cstdint>

#include "MvCameraControl.h"
#include "opencv2/core/mat.hpp"

namespace hik_camera
{
// 相机输出的原始像素格式；Bayer 是彩色传感器的原始数据，还不是三通道彩色图
enum class PixelFormat
{
  Mono8,
  BayerRG8,
  BayerBG8,
  BayerGR8,
  BayerGB8,
  RGB8,
  BGR8
};

// 封装海康 MVS SDK：打开相机、读取图像，并在对象销毁时释放资源
class Camera
{
public:
  Camera() = default;
  ~Camera();

  // 相机句柄和帧缓冲区只能由一个 Camera 对象管理，禁止复制
  Camera(const Camera &) = delete;
  Camera & operator=(const Camera &) = delete;

  // index 是 SDK 枚举到的相机序号，从 0 开始；失败时抛出异常
  void open(int64_t index);

  // 返回的 Mat 直接引用 SDK 的缓冲区，没有复制原始像素
  // 图像只在下一次 read() 开始前或 Camera 销毁前有效；
  // 如果要保存到之后使用，请在此之前调用 image.clone()
  cv::Mat read();

  // 获取最近一次 read() 得到的原始像素格式，供显示时选择颜色转换方式
  PixelFormat format() const;

private:
  // handle_ 是 SDK 的相机句柄；frame_ 保存当前借用的帧及其信息
  void * handle_ = nullptr;
  MV_FRAME_OUT frame_{};
  PixelFormat format_ = PixelFormat::Mono8;

  // 记录各步骤是否成功，确保中途出错时只释放已经获得的资源
  bool initialized_ = false;
  bool opened_ = false;
  bool grabbing_ = false;
  bool frame_acquired_ = false;
};
}  // namespace hik_camera
