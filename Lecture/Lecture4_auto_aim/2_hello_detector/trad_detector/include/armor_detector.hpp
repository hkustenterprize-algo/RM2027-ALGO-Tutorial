#pragma once

#include <array>
#include <vector>

#include <opencv2/opencv.hpp>

// ============================================================================
// 传统视觉装甲板检测器 例程
//
// 整体流水线（规则驱动）：
//   BGR 原图
//     └─► 1. binarizeImage()  : 灰度化 + 固定阈值二值化（压黑背景，突出主动发光灯条）
//     └─► 2. findLightbars()  : 提取外轮廓 + 最小外接旋转矩形 + 几何筛选 + 红蓝判色
//     └─► 3. matchLightbars() : 左右灯条两两配对 + 几何一致性检验 + 输出 4 个有序角点
// ============================================================================

/// 装甲板灯条颜色（敌我区分依据）
enum class ArmorColor
{
    RED,
    BLUE
};

/// 候选灯条：由最小外接旋转矩形（cv::RotatedRect）提取出的几何与颜色信息
struct Lightbar
{
    cv::Point2f top;         // 灯条上端点（图像坐标系 y 轴向下，故 top.y < bottom.y）
    cv::Point2f bottom;      // 灯条下端点（bottom.y > top.y）
    cv::Point2f center;      // 灯条中心点 = (top + bottom) / 2
    float length = 0.0f;     // 灯条长度（旋转矩形长边，单位：像素）
    float width = 0.0f;      // 灯条宽度（旋转矩形短边，单位：像素）
    float tilt_deg = 0.0f;   // 与竖直方向的夹角（单位：度，0° 表示完全竖直）
    cv::RotatedRect rect;    // 最小外接旋转矩形（用于可视化调试）
    ArmorColor color = ArmorColor::RED;
};

/// 配对得到的装甲板：核心输出是用于后续 PnP 位姿解算的 4 个有序关键点
struct Armor
{
    Lightbar left_light;     // 左侧灯条
    Lightbar right_light;    // 右侧灯条

    // 4 个有序角点，按固定顺序排列（与 yolo_detector / 4_hello_solver 保持一致）：
    //   corners[0] = 左上 (left_light.top)
    //   corners[1] = 右上 (right_light.top)
    //   corners[2] = 右下 (right_light.bottom)
    //   corners[3] = 左下 (left_light.bottom)
    // 注：在 4.2 节调用 cv::solvePnP 时，3D 物理坐标必须与这里的 2D 点序严格一一对应
    std::array<cv::Point2f, 4> corners;
    ArmorColor color = ArmorColor::RED;
};

/// 步骤 1：BGR 彩图转灰度图，并按阈值 binary_thresh 二值化
cv::Mat binarizeImage(const cv::Mat & bgr_img, int binary_thresh);

/// 步骤 2：从二值图提取外轮廓，筛选出符合灯条几何特征的候选灯条并判定颜色
std::vector<Lightbar> findLightbars(const cv::Mat & bgr_img, const cv::Mat & binary_img);

/// 步骤 3：把候选灯条两两配对，筛出真实装甲板并输出 4 个有序角点
std::vector<Armor> matchLightbars(const std::vector<Lightbar> & lightbars);

/// 调试可视化：在图像上画出候选灯条旋转框、装甲板外框、对角线与 0~3 角点编号
void drawResult(
    cv::Mat & canvas,
    const std::vector<Lightbar> & lightbars,
    const std::vector<Armor> & armors);
