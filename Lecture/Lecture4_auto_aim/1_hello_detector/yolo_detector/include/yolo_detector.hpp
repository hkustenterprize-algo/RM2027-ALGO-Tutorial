#pragma once

#include <array>
#include <string>
#include <vector>

#include <opencv2/opencv.hpp>
#include <openvino/openvino.hpp>

// ============================================================================
// 基于 OpenVINO 的四点装甲板 YOLOv5 推理封装
//
// 设计思想（分层解耦）：
//   底层推理引擎（OpenVINO 模型加载、预处理、张量解析、NMS 去重）全部封装在
//   YoloDetector 类内部；上层调用 `detector.detect(frame)` 即可拿到结构化的
//   ArmorDetection 列表（4 个有序角点 + 颜色 + 兵种 + 置信度）。
// ============================================================================

/// 装甲板颜色类别（顺序与模型输出第 9~12 列一致）
enum class ArmorColor
{
    BLUE = 0,        // 蓝色装甲板
    RED = 1,         // 红色装甲板
    EXTINGUISH = 2,  // 熄灭 / 灰色装甲板
    PURPLE = 3       // 紫色装甲板
};

/// 单个装甲板的神经网络检测结果
struct ArmorDetection
{
    // 4 个有序角点（像素坐标），统一调整为顺时针顺序：
    //   points[0] = 左上 (TL)
    //   points[1] = 右上 (TR)
    //   points[2] = 右下 (BR)
    //   points[3] = 左下 (BL)
    // 注：该点序与 4.2 节 2_hello_solver 中的 solvePnP 3D 模型点序严格一致
    std::array<cv::Point2f, 4> points;

    cv::Point2f center;                   // 4 个角点的几何中心（像素坐标）
    cv::Rect box;                         // 包围 4 个角点的正外接矩形
    float confidence = 0.0f;              // 目标置信度，范围 [0, 1]
    ArmorColor color = ArmorColor::BLUE;  // 识别出的灯条颜色
    int number_id = 0;                    // 兵种编号：0=哨兵, 1=英雄1, 2=工程2, 3~5=步兵, 6=前哨站, 7=基地
};

/// 四点装甲板 YOLOv5 推理器（RAII 封装：构造时编译模型，析构时自动释放资源）
class YoloDetector
{
public:
    /// 构造函数：读取 OpenVINO IR 模型（.xml + 同名 .bin）并编译到指定推理设备
    explicit YoloDetector(
        const std::string & model_path,
        float score_threshold = 0.8f,
        float nms_threshold = 0.3f,
        const std::string & device = "CPU");

    /// 对单帧 BGR 彩色图像执行端到端推理，返回通过 NMS 后的所有装甲板检测结果
    std::vector<ArmorDetection> detect(const cv::Mat & bgr_img);

private:
    static constexpr int kInputSize = 640;  // 本模型训练时固定的输入边长 640×640

    float score_threshold_;
    float nms_threshold_;

    ov::Core core_;                     // OpenVINO 运行时核心，负责读取与编译模型
    ov::CompiledModel compiled_model_;  // 已针对目标硬件优化编译好的可执行网络
    ov::InferRequest infer_request_;    // 复用同一个推理请求对象，避免每帧重复分配内存
};

/// 辅助函数：将颜色枚举转为可读字符串（"BLUE" / "RED" / "GRAY" / "PURPLE"）
std::string colorToString(ArmorColor color);

/// 辅助函数：将兵种编号转为可读名称（"Sentry" / "1" / ... / "Base"）
std::string numberToString(int number_id);

/// 辅助函数：在画面上框出装甲板并标出 4 个有序角点（0~3）
void drawArmor(cv::Mat & image, const ArmorDetection & armor);
