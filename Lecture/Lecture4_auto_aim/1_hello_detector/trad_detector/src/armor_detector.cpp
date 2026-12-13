#include "armor_detector.hpp"

#include <algorithm>
#include <cmath>

namespace
{
// ============================================================================
// 辅助函数：判定单根灯条是红方还是蓝方
//
// 原理：
//   在低曝光画面里，LED 灯条的中心核心常常过曝发白（B≈255, G≈255, R≈255），
//   但灯条边缘一圈光晕会明显偏向自身的真实颜色。
//   因此直接统计轮廓外接矩形内所有像素的 R 通道总和与 B 通道总和：
//     - sum_r >= sum_b  →  红方灯条 (ArmorColor::RED)
//     - sum_r <  sum_b  →  蓝方灯条 (ArmorColor::BLUE)
//   （OpenCV 的 cv::Vec3b 通道顺序为 [0]=B, [1]=G, [2]=R）
// ============================================================================
ArmorColor judgeLightbarColor(
    const cv::Mat & bgr_img,
    const std::vector<cv::Point> & contour)
{
    // 先取轮廓的正外接矩形，并与整图边界求交集，防止越界访问像素
    cv::Rect roi = cv::boundingRect(contour) & cv::Rect(0, 0, bgr_img.cols, bgr_img.rows);
    int sum_r = 0;
    int sum_b = 0;

    for (int y = roi.y; y < roi.y + roi.height; ++y) {
        const auto * row_ptr = bgr_img.ptr<cv::Vec3b>(y);
        for (int x = roi.x; x < roi.x + roi.width; ++x) {
            sum_b += row_ptr[x][0];  // B 通道
            sum_r += row_ptr[x][2];  // R 通道
        }
    }
    return (sum_r >= sum_b) ? ArmorColor::RED : ArmorColor::BLUE;
}
}  // namespace

// ============================================================================
// 步骤 1：图像预处理 —— 灰度化 + 阈值二值化
//
// 为什么压低曝光 + 固定阈值就能把灯条抠出来？
//   普通背景靠反射环境光，低曝光下亮度很低；装甲板灯条是主动发光体，亮度极高。
//   因此只需要把 BGR 三通道转成单通道灰度图（亮度图），再用阈值切一刀：
//     - 亮度 > binary_thresh  → 设为 255（纯白，前景候选区域）
//     - 亮度 <= binary_thresh → 设为   0（纯黑，背景）
// ============================================================================
cv::Mat binarizeImage(const cv::Mat & bgr_img, int binary_thresh)
{
    cv::Mat gray_img;
    cv::Mat binary_img;

    // 1. BGR 彩色图 (CV_8UC3) → 单通道灰度图 (CV_8UC1)
    cv::cvtColor(bgr_img, gray_img, cv::COLOR_BGR2GRAY);

    // 2. 固定阈值二值化：高于 binary_thresh 的像素变成 255，其余归 0
    //    调参体会：阈值太低会把反光背景放进来；阈值太高会把灯条截断成几段
    cv::threshold(gray_img, binary_img, binary_thresh, 255, cv::THRESH_BINARY);

    return binary_img;
}

// ============================================================================
// 步骤 2：轮廓检测 + 最小外接旋转矩形 + 几何筛选候选灯条
//
// 目标：从二值图的白色连通块里，过滤掉小噪点、圆形反光、天花板横向灯管，
//       只保留「细长且近似竖直」的候选灯条，并提取其上下端点与颜色。
// ============================================================================
std::vector<Lightbar> findLightbars(const cv::Mat & bgr_img, const cv::Mat & binary_img)
{
    std::vector<Lightbar> lightbars;
    if (binary_img.empty()) {
        return lightbars;
    }

    // 1. 查找二值图中所有白色连通区域的外边界轮廓
    //    - cv::RETR_EXTERNAL  : 只找最外层轮廓（忽略灯条内部空洞）
    //    - cv::CHAIN_APPROX_NONE : 保留轮廓上的全部边界点，便于后续精确拟合
    std::vector<std::vector<cv::Point>> contours;
    cv::findContours(binary_img, contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_NONE);

    for (const auto & contour : contours) {
        // 2. 面积过滤：剔除极小的孤立亮斑/传感器噪点
        //    （如果目标在非常远的距离，这个阈值可能需要调小，这也是传统方法参数敏感的体现）
        if (cv::contourArea(contour) < 30.0) {
            continue;
        }

        // 3. 拟合最小外接旋转矩形（cv::RotatedRect）
        //    相比正外接矩形 cv::boundingRect，旋转矩形能贴合倾斜的灯条，
        //    从而准确拿到灯条的真实长度、宽度和倾斜方向。
        cv::RotatedRect rect = cv::minAreaRect(contour);
        cv::Point2f pts[4];
        rect.points(pts);  // 取出旋转矩形的 4 个顶点（按顺时针或逆时针依次排列）

        // 4. 区分旋转矩形的长边（灯条长度）与短边（灯条宽度），并计算上下端点
        //    注意：不直接依赖 rect.angle，因为 OpenCV 不同版本对 RotatedRect::angle 的定义有差异；
        //    直接比较相邻两边长度来找两条短边的中点，是最稳健、无歧义的做法。
        float edge01 = static_cast<float>(cv::norm(pts[0] - pts[1]));
        float edge12 = static_cast<float>(cv::norm(pts[1] - pts[2]));
        cv::Point2f p1, p2;
        float width = 0.0f;
        float length = 0.0f;
        if (edge01 < edge12) {
            // edge01 是短边 → pts[0]-pts[1] 和 pts[2]-pts[3] 是灯条的两端
            p1 = (pts[0] + pts[1]) * 0.5f;
            p2 = (pts[2] + pts[3]) * 0.5f;
            width = edge01;
            length = edge12;
        } else {
            // edge12 是短边 → pts[1]-pts[2] 和 pts[3]-pts[0] 是灯条的两端
            p1 = (pts[1] + pts[2]) * 0.5f;
            p2 = (pts[3] + pts[0]) * 0.5f;
            width = edge12;
            length = edge01;
        }

        if (length < 1e-3f) {
            continue;
        }

        // 5. 确定上端点 top 与下端点 bottom
        //    图像坐标系原点在左上角，y 轴向下，所以 y 较小的是上端点 top，y 较大的是下端点 bottom
        cv::Point2f top = (p1.y < p2.y) ? p1 : p2;
        cv::Point2f bottom = (p1.y < p2.y) ? p2 : p1;

        // 6. 计算灯条方向向量与竖直方向（+y 轴）的夹角（单位：度）
        //    完全竖直时 vec.x == 0, vec.y > 0 → atan2(0, vec.y) == 0°
        //    完全水平时 vec.y == 0 → atan2(|vec.x|, 0) == 90°
        cv::Point2f vec = bottom - top;
        float tilt_deg =
            std::abs(std::atan2(vec.x, vec.y)) * 180.0f / static_cast<float>(CV_PI);

        // 7. 单灯条几何筛选：
        //    - width / length < 0.5 : 必须足够细长（滤掉圆形/方形反光斑）
        //    - tilt_deg < 35°       : 必须大致竖直（滤掉天花板横灯管、地面横向反光）
        if (width / length >= 0.5f || tilt_deg >= 35.0f) {
            continue;
        }

        Lightbar lb;
        lb.top = top;
        lb.bottom = bottom;
        lb.center = (top + bottom) * 0.5f;
        lb.length = length;
        lb.width = width;
        lb.tilt_deg = tilt_deg;
        lb.rect = rect;
        lb.color = judgeLightbarColor(bgr_img, contour);
        lightbars.push_back(lb);
    }

    return lightbars;
}

// ============================================================================
// 步骤 3：灯条两两配对 + 装甲板几何验证 + 组装 4 个有序关键点
//
// 目标：把通过单灯条筛选的候选灯条两两组合，利用装甲板已知的几何先验
//       （同色、长度接近、宽高比合理、连线接近水平）筛出真正的装甲板。
// ============================================================================
std::vector<Armor> matchLightbars(const std::vector<Lightbar> & lightbars)
{
    std::vector<Armor> armors;
    if (lightbars.size() < 2) {
        return armors;
    }

    // 1. 先按中心点 x 坐标从左到右排序，这样内层循环中 i < j 自然满足 left 在左、right 在右
    std::vector<Lightbar> sorted = lightbars;
    std::sort(sorted.begin(), sorted.end(), [](const Lightbar & a, const Lightbar & b) {
        return a.center.x < b.center.x;
    });

    // 2. 枚举所有无序灯条对 (left, right)
    for (size_t i = 0; i < sorted.size(); ++i) {
        for (size_t j = i + 1; j < sorted.size(); ++j) {
            const Lightbar & left = sorted[i];
            const Lightbar & right = sorted[j];

            // 规则 1：同色检验 —— 同一块装甲板的左右灯条必定同为红或同为蓝
            if (left.color != right.color) {
                continue;
            }

            // 规则 2：长度比检验 —— 两根灯条真实长度相同，但斜视时有近大远小的透视变形，
            //         因此允许短/长比低至 0.6，但不能相差悬殊
            float len_ratio = std::min(left.length, right.length) /
                              std::max(left.length, right.length);
            if (len_ratio < 0.6f) {
                continue;
            }

            // 规则 3：宽高比（中心距 / 平均灯条长）检验
            //         官方小装甲板物理比例约 135mm / 56mm ≈ 2.41，大装甲板约 230mm / 56mm ≈ 4.11；
            //         斜视时水平投影会缩短，故把合理范围放宽到 [1.2, 5.0]
            float avg_len = (left.length + right.length) * 0.5f;
            float center_dist_ratio =
                static_cast<float>(cv::norm(right.center - left.center)) / avg_len;
            if (center_dist_ratio < 1.2f || center_dist_ratio > 5.0f) {
                continue;
            }

            // 规则 4：水平连线倾角检验 —— 正常情况下装甲板左右灯条中心的连线应大致水平
            //         过滤掉上下错位很远的无关灯条误配
            cv::Point2f diff = right.center - left.center;
            float pair_angle_deg =
                std::abs(std::atan2(diff.y, diff.x)) * 180.0f / static_cast<float>(CV_PI);
            if (pair_angle_deg >= 25.0f) {
                continue;
            }

            // 规则 5：组装 4 个有序关键点：0(左下) → 1(左上) → 2(右上) → 3(右下)
            Armor armor;
            armor.left_light = left;
            armor.right_light = right;
            armor.corners = {left.bottom, left.top, right.top, right.bottom};
            armor.color = left.color;
            armors.push_back(armor);
        }
    }

    return armors;
}
