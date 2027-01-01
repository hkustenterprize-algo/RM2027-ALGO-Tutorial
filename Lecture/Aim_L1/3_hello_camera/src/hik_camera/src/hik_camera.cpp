#include "hik_camera/hik_camera.hpp"

#include <cstdio>
#include <cstring>

#include <opencv2/imgproc.hpp>

#include "MvCameraControl.h"

namespace hik_camera
{
namespace
{

std::string formatError(const char * step, int code)
{
  char buf[32];
  std::snprintf(buf, sizeof(buf), "0x%08x", static_cast<unsigned int>(code));
  return std::string(step) + " 失败 (错误码 " + buf + ")";
}

// 将海康 SDK 原始帧数据转换为 OpenCV 标准 BGR8 图像
bool convertFrameToBgr(const MV_FRAME_OUT & frame, cv::Mat & bgr_out, std::string & err)
{
  const int width = static_cast<int>(frame.stFrameInfo.nWidth);
  const int height = static_cast<int>(frame.stFrameInfo.nHeight);
  if (width <= 0 || height <= 0 || frame.pBufAddr == nullptr) {
    err = "SDK 返回了空图像帧";
    return false;
  }

  const auto pixel_type = frame.stFrameInfo.enPixelType;
  switch (pixel_type) {
    case PixelType_Gvsp_BGR8_Packed: {
      cv::Mat raw(height, width, CV_8UC3, frame.pBufAddr);
      raw.copyTo(bgr_out);
      return true;
    }
    case PixelType_Gvsp_RGB8_Packed: {
      cv::Mat raw(height, width, CV_8UC3, frame.pBufAddr);
      cv::cvtColor(raw, bgr_out, cv::COLOR_RGB2BGR);
      return true;
    }
    case PixelType_Gvsp_Mono8: {
      cv::Mat raw(height, width, CV_8UC1, frame.pBufAddr);
      cv::cvtColor(raw, bgr_out, cv::COLOR_GRAY2BGR);
      return true;
    }
    case PixelType_Gvsp_BayerRG8: {
      cv::Mat raw(height, width, CV_8UC1, frame.pBufAddr);
      cv::cvtColor(raw, bgr_out, cv::COLOR_BayerRGGB2BGR);
      return true;
    }
    case PixelType_Gvsp_BayerBG8: {
      cv::Mat raw(height, width, CV_8UC1, frame.pBufAddr);
      cv::cvtColor(raw, bgr_out, cv::COLOR_BayerBGGR2BGR);
      return true;
    }
    case PixelType_Gvsp_BayerGR8: {
      cv::Mat raw(height, width, CV_8UC1, frame.pBufAddr);
      cv::cvtColor(raw, bgr_out, cv::COLOR_BayerGRBG2BGR);
      return true;
    }
    case PixelType_Gvsp_BayerGB8: {
      cv::Mat raw(height, width, CV_8UC1, frame.pBufAddr);
      cv::cvtColor(raw, bgr_out, cv::COLOR_BayerGBRG2BGR);
      return true;
    }
    default: {
      err = formatError("不支持的像素格式（请在 MVS 中设为 Bayer8/RGB8/BGR8/Mono8）",
        static_cast<int>(pixel_type));
      return false;
    }
  }
}

}  // namespace

HikCamera::HikCamera(const HikCameraConfig & config) : config_(config) {}

HikCamera::~HikCamera()
{
  close();
}

bool HikCamera::open()
{
  if (grabbing_) {
    return true;
  }
  close();

  // 1. 初始化海康 MVS SDK
  int ret = MV_CC_Initialize();
  if (ret != MV_OK) {
    last_error_ = formatError("MV_CC_Initialize", ret);
    return false;
  }
  sdk_initialized_ = true;

  // 2. 枚举当前连接的 USB 与网口（GigE）海康相机
  MV_CC_DEVICE_INFO_LIST devices{};
  ret = MV_CC_EnumDevices(MV_USB_DEVICE | MV_GIGE_DEVICE, &devices);
  if (ret != MV_OK) {
    last_error_ = formatError("MV_CC_EnumDevices", ret);
    close();
    return false;
  }
  if (devices.nDeviceNum == 0) {
    last_error_ = "未检测到海康相机，请检查 USB 连接或虚拟机 USB 共享设置";
    close();
    return false;
  }
  if (config_.camera_index < 0 ||
    static_cast<unsigned int>(config_.camera_index) >= devices.nDeviceNum)
  {
    last_error_ = "camera_index=" + std::to_string(config_.camera_index) +
      " 越界，当前仅检测到 " + std::to_string(devices.nDeviceNum) + " 台相机";
    close();
    return false;
  }

  // 3. 创建设备句柄并打开相机
  ret = MV_CC_CreateHandle(&handle_, devices.pDeviceInfo[config_.camera_index]);
  if (ret != MV_OK) {
    last_error_ = formatError("MV_CC_CreateHandle", ret);
    close();
    return false;
  }
  ret = MV_CC_OpenDevice(handle_);
  if (ret != MV_OK) {
    last_error_ = formatError("MV_CC_OpenDevice（可能被 MVS 客户端或其他进程占用）", ret);
    close();
    return false;
  }
  device_opened_ = true;

  // 4. 配置常用采集参数：关闭外触发，按需设置手动曝光与增益
  MV_CC_SetEnumValue(handle_, "TriggerMode", 0);
  if (config_.exposure_us > 0.0) {
    MV_CC_SetEnumValue(handle_, "ExposureAuto", 0);
    MV_CC_SetFloatValue(handle_, "ExposureTime", static_cast<float>(config_.exposure_us));
  }
  if (config_.gain >= 0.0) {
    MV_CC_SetEnumValue(handle_, "GainAuto", 0);
    MV_CC_SetFloatValue(handle_, "Gain", static_cast<float>(config_.gain));
  }

  // 5. 设置 SDK 内部缓存节点数并开始连续取流
  MV_CC_SetImageNodeNum(handle_, 4);
  ret = MV_CC_StartGrabbing(handle_);
  if (ret != MV_OK) {
    last_error_ = formatError("MV_CC_StartGrabbing", ret);
    close();
    return false;
  }
  grabbing_ = true;
  last_error_.clear();
  return true;
}

void HikCamera::close()
{
  // 按申请资源的相反顺序安全释放：停流 -> 关设备 -> 销毁句柄 -> 反初始化 SDK
  if (grabbing_ && handle_ != nullptr) {
    MV_CC_StopGrabbing(handle_);
    grabbing_ = false;
  }
  if (device_opened_ && handle_ != nullptr) {
    MV_CC_CloseDevice(handle_);
    device_opened_ = false;
  }
  if (handle_ != nullptr) {
    MV_CC_DestroyHandle(handle_);
    handle_ = nullptr;
  }
  if (sdk_initialized_) {
    MV_CC_Finalize();
    sdk_initialized_ = false;
  }
}

bool HikCamera::read(cv::Mat & bgr_frame)
{
  if (!grabbing_ || handle_ == nullptr) {
    last_error_ = "相机尚未打开";
    return false;
  }

  // 从 SDK 内部队列借出一帧原始图像
  MV_FRAME_OUT frame{};
  int ret = MV_CC_GetImageBuffer(handle_, &frame, static_cast<unsigned int>(config_.timeout_ms));
  if (ret != MV_OK) {
    last_error_ = formatError("MV_CC_GetImageBuffer", ret);
    return false;
  }

  // 转换为独立持有的 OpenCV BGR8 图像，随后立即归还 SDK 缓冲区
  bool ok = convertFrameToBgr(frame, bgr_frame, last_error_);
  MV_CC_FreeImageBuffer(handle_, &frame);
  return ok;
}

}  // namespace hik_camera
