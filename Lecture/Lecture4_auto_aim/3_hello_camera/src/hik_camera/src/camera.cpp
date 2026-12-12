#include "camera.hpp"

#include <cstdio>
#include <limits>
#include <stdexcept>
#include <string>

namespace hik_camera
{
namespace
{
// SDK 返回 MV_OK 表示成功；否则把操作名和十六进制错误码交给调用者
void check(int result, const char * operation)
{
  if (result != MV_OK) {
    char code[16];
    std::snprintf(code, sizeof(code), "0x%08x", static_cast<unsigned int>(result));
    throw std::runtime_error(std::string(operation) + " failed: " + code);
  }
}

// 析构时也要报告释放错误，但不能像普通函数一样抛出异常
void report(int result, const char * operation)
{
  if (result != MV_OK) {
    std::fprintf(stderr, "%s failed: 0x%08x\n", operation, static_cast<unsigned int>(result));
  }
}

// 把海康 SDK 的像素格式转换成示例中使用的格式
PixelFormat pixel_format(MvGvspPixelType type)
{
  switch (type) {
    case PixelType_Gvsp_Mono8: return PixelFormat::Mono8;
    case PixelType_Gvsp_BayerRG8: return PixelFormat::BayerRG8;
    case PixelType_Gvsp_BayerBG8: return PixelFormat::BayerBG8;
    case PixelType_Gvsp_BayerGR8: return PixelFormat::BayerGR8;
    case PixelType_Gvsp_BayerGB8: return PixelFormat::BayerGB8;
    case PixelType_Gvsp_RGB8_Packed: return PixelFormat::RGB8;
    case PixelType_Gvsp_BGR8_Packed: return PixelFormat::BGR8;
    default:
      char code[16];
      std::snprintf(code, sizeof(code), "0x%08x", static_cast<unsigned int>(type));
      throw std::runtime_error(
              std::string("Unsupported pixel format ") + code +
              "; select Bayer8, Mono8, RGB8 or BGR8 in MVS");
  }
}
}  // namespace

void Camera::open(int64_t index)
{
  // 1. 初始化 SDK；一个 Camera 对象不能重复打开
  if (initialized_) {
    throw std::runtime_error("Camera is already initialized");
  }
  check(MV_CC_Initialize(), "MV_CC_Initialize");
  initialized_ = true;

  // 2. 搜索网口（GigE）和 USB 相机，再检查传入的相机序号
  MV_CC_DEVICE_INFO_LIST devices{};
  check(MV_CC_EnumDevices(MV_GIGE_DEVICE | MV_USB_DEVICE, &devices), "MV_CC_EnumDevices");
  if (index < 0 || static_cast<uint64_t>(index) >= devices.nDeviceNum) {
    throw std::runtime_error(
            "camera_index is out of range; detected " + std::to_string(devices.nDeviceNum) +
            " camera(s)");
  }

  // 3. 为选中的相机创建句柄并打开设备
  check(MV_CC_CreateHandle(&handle_, devices.pDeviceInfo[index]), "MV_CC_CreateHandle");
  check(MV_CC_OpenDevice(handle_), "MV_CC_OpenDevice");
  opened_ = true;
  // 4. 关闭触发模式，设置 SDK 帧缓冲区数量，然后开始连续取流
  // 缓冲区数量是 SDK 内部可用的帧数，不代表 ROS 话题队列
  check(MV_CC_SetEnumValue(handle_, "TriggerMode", 0), "Disable TriggerMode");
  check(MV_CC_SetImageNodeNum(handle_, 4), "MV_CC_SetImageNodeNum");
  check(MV_CC_StartGrabbing(handle_), "MV_CC_StartGrabbing");
  grabbing_ = true;
}

Camera::~Camera()
{
  // 按获取资源的相反顺序清理：先归还图像，再停流、关设备、销毁句柄和 SDK
  // 标志位使 open() 中途失败时也能安全清理已完成的步骤
  if (frame_acquired_) {
    report(MV_CC_FreeImageBuffer(handle_, &frame_), "MV_CC_FreeImageBuffer");
  }
  if (grabbing_) {
    report(MV_CC_StopGrabbing(handle_), "MV_CC_StopGrabbing");
  }
  if (opened_) {
    report(MV_CC_CloseDevice(handle_), "MV_CC_CloseDevice");
  }
  if (handle_) {
    report(MV_CC_DestroyHandle(handle_), "MV_CC_DestroyHandle");
  }
  if (initialized_) {
    report(MV_CC_Finalize(), "MV_CC_Finalize");
  }
}

cv::Mat Camera::read()
{
  // 1. read() 只能在成功开始取流后调用
  if (!grabbing_) {
    throw std::runtime_error("Camera is not grabbing");
  }
  // 2. 归还上一帧，再从 SDK 借下一帧；此时上一帧对应的 Mat 已不能使用
  if (frame_acquired_) {
    check(MV_CC_FreeImageBuffer(handle_, &frame_), "MV_CC_FreeImageBuffer");
    frame_acquired_ = false;
  }
  frame_ = {};
  // 最多等待 100 毫秒；SDK 返回帧缓冲区的地址，而不是把像素复制给 Mat
  check(MV_CC_GetImageBuffer(handle_, &frame_, 100), "MV_CC_GetImageBuffer");
  frame_acquired_ = true;

  // 3. 读取图像格式和尺寸；扩展宽高非零时优先使用扩展字段
  const MV_FRAME_OUT_INFO_EX & info = frame_.stFrameInfo;
  format_ = pixel_format(info.enPixelType);
  const uint32_t width = info.nExtendWidth ? info.nExtendWidth : info.nWidth;
  const uint32_t height = info.nExtendHeight ? info.nExtendHeight : info.nHeight;
  // RGB8/BGR8 是三通道；Mono8 和 Bayer8 的原始数据是单通道
  const int channels = (format_ == PixelFormat::RGB8 || format_ == PixelFormat::BGR8) ? 3 : 1;
  const uint64_t image_size = static_cast<uint64_t>(width) * height * channels;
  const uint64_t available = info.nFrameLenEx ? info.nFrameLenEx : info.nFrameLen;
  // 检查缓冲区地址、尺寸以及可用字节数，避免用不完整数据构造 Mat
  if (!frame_.pBufAddr || width == 0 || height == 0 ||
    width > static_cast<uint32_t>(std::numeric_limits<int>::max()) ||
    height > static_cast<uint32_t>(std::numeric_limits<int>::max()) ||
    image_size > available)
  {
    throw std::runtime_error("Invalid or incomplete camera frame");
  }

  // 4. 用 SDK 的地址构造 Mat：这里只创建 Mat 头部，不复制图像像素
  // Mat 不拥有这块缓冲区；Camera 会在下一次 read() 或析构时归还它
  return cv::Mat(
    static_cast<int>(height), static_cast<int>(width), CV_8UC(channels), frame_.pBufAddr);
}

PixelFormat Camera::format() const
{
  return format_;
}
}  // namespace hik_camera
