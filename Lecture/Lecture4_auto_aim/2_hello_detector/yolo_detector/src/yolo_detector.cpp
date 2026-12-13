#include "yolo_detector.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

#include <opencv2/dnn.hpp>
#include <openvino/core/preprocess/pre_post_process.hpp>

namespace
{
// ============================================================================
// 辅助函数：数值稳定的 Sigmoid 激活函数
//
// 本模型的第 8 列输出的是未经激活的原始打分（logit，范围 (-∞, +∞)），
// 通过 sigmoid(x) = 1 / (1 + e^-x) 将其映射到 (0, 1) 区间作为目标置信度。
// ============================================================================
float sigmoid(float x)
{
    if (x >= 0.0f) {
        return 1.0f / (1.0f + std::exp(-x));
    }
    float exp_x = std::exp(x);
    return exp_x / (1.0f + exp_x);
}
}  // namespace

// ============================================================================
// 1. 构造函数：加载 OpenVINO IR 模型并把预处理融合进推理计算图
// ============================================================================
YoloDetector::YoloDetector(
    const std::string & model_path,
    float score_threshold,
    float nms_threshold,
    const std::string & device)
: score_threshold_(score_threshold), nms_threshold_(nms_threshold)
{
    // 步骤 1.1：读取模型结构（.xml）及同目录同名权重文件（.bin）
    std::shared_ptr<ov::Model> model = core_.read_model(model_path);

    // 步骤 1.2：使用 PrePostProcessor 将图像格式转换直接编译进计算图
    //   说明外部输入（OpenCV 的 u8/BGR/NHWC）与模型内部期望（f32/RGB/NCHW 且归一化到 [0,1]）
    ov::preprocess::PrePostProcessor ppp(model);
    auto & input = ppp.input();

    input.tensor()
        .set_element_type(ov::element::u8)
        .set_shape({1, kInputSize, kInputSize, 3})
        .set_layout("NHWC")
        .set_color_format(ov::preprocess::ColorFormat::BGR);

    input.model().set_layout("NCHW");

    input.preprocess()
        .convert_element_type(ov::element::f32)
        .convert_color(ov::preprocess::ColorFormat::RGB)
        .scale(255.0f);

    model = ppp.build();

    // 步骤 1.3：针对目标硬件以低延迟模式（LATENCY）编译模型，并创建可复用的推理请求
    compiled_model_ = core_.compile_model(
        model, device, ov::hint::performance_mode(ov::hint::PerformanceMode::LATENCY));
    infer_request_ = compiled_model_.create_infer_request();
}

// ============================================================================
// 2. 推理主流程：Letterbox 等比例缩放 → 模型前向推理 → 张量解码 → NMS 去重
// ============================================================================
std::vector<ArmorDetection> YoloDetector::detect(const cv::Mat & bgr_img)
{
    if (bgr_img.empty() || bgr_img.type() != CV_8UC3) {
        throw std::runtime_error("YoloDetector::detect 需要非空的 8 位 3 通道 BGR 图像 (CV_8UC3)");
    }

    // 步骤 2.1：Letterbox 等比例缩放 + 右下补黑边（防止装甲板被拉伸变形）
    //   左上角对齐（无偏移量），还原回原图坐标时直接除以 scale 即可
    const double scale = std::min(
        static_cast<double>(kInputSize) / bgr_img.cols,
        static_cast<double>(kInputSize) / bgr_img.rows);
    const int resized_w = static_cast<int>(bgr_img.cols * scale);
    const int resized_h = static_cast<int>(bgr_img.rows * scale);
    if (resized_w <= 0 || resized_h <= 0) {
        throw std::runtime_error("输入图像尺寸异常，无法缩放到 640x640");
    }

    cv::Mat input_canvas(kInputSize, kInputSize, CV_8UC3, cv::Scalar(0, 0, 0));
    cv::resize(bgr_img, input_canvas(cv::Rect(0, 0, resized_w, resized_h)), cv::Size(resized_w, resized_h));

    // 步骤 2.2：零拷贝封装输入张量并执行前向推理
    ov::Tensor input_tensor(ov::element::u8, {1, kInputSize, kInputSize, 3}, input_canvas.data);
    infer_request_.set_input_tensor(input_tensor);
    infer_request_.infer();

    ov::Tensor output_tensor = infer_request_.get_output_tensor();
    const ov::Shape output_shape = output_tensor.get_shape();
    if (output_shape.size() != 3 || output_shape[0] != 1 || output_shape[2] != 22 ||
        output_tensor.get_element_type() != ov::element::f32) {
        throw std::runtime_error("模型输出张量格式不匹配，预期 [1, N, 22] 的 float32 输出");
    }

    // 步骤 2.3：逐行解析候选预测结果
    //   每行 22 个 float：[0..7] 4个角点坐标 | [8] 置信度logit | [9..12] 4色分数 | [13..21] 9类兵种分数
    std::vector<ArmorDetection> candidates;
    std::vector<cv::Rect> candidate_boxes;
    std::vector<float> candidate_scores;

    const float * data = output_tensor.data<const float>();
    const size_t num_rows = output_shape[1];
    const size_t row_stride = output_shape[2];

    for (size_t r = 0; r < num_rows; ++r) {
        const float * row = data + r * row_stride;

        const float confidence = sigmoid(row[8]);
        if (!std::isfinite(confidence) || confidence < score_threshold_) {
            continue;
        }

        const int color_id = static_cast<int>(std::max_element(row + 9, row + 13) - (row + 9));
        const int number_id = static_cast<int>(std::max_element(row + 13, row + 22) - (row + 13));
        if (number_id == 8) {
            continue;  // 编号 8 代表非装甲板
        }

        // 将模型原始角点顺序 [左上, 左下, 右下, 右上] 重排为顺时针 [0:左上, 1:右上, 2:右下, 3:左下]
        constexpr int kPointOffsets[4] = {0, 6, 4, 2};
        ArmorDetection armor;
        armor.confidence = confidence;
        armor.color = static_cast<ArmorColor>(color_id);
        armor.number_id = number_id;

        bool valid = true;
        cv::Point2f center_sum(0.0f, 0.0f);
        for (int i = 0; i < 4; ++i) {
            const float x = static_cast<float>(row[kPointOffsets[i]] / scale);
            const float y = static_cast<float>(row[kPointOffsets[i] + 1] / scale);
            if (!std::isfinite(x) || !std::isfinite(y) ||
                x < 0.0f || x >= static_cast<float>(bgr_img.cols) ||
                y < 0.0f || y >= static_cast<float>(bgr_img.rows)) {
                valid = false;
                break;
            }
            armor.points[i] = cv::Point2f(x, y);
            center_sum += armor.points[i];
        }
        if (!valid) {
            continue;
        }

        armor.center = center_sum * 0.25f;
        std::vector<cv::Point2f> pts_vec(armor.points.begin(), armor.points.end());
        armor.box = cv::boundingRect(pts_vec);
        if (armor.box.width <= 1 || armor.box.height <= 1) {
            continue;
        }

        candidates.push_back(armor);
        candidate_boxes.push_back(armor.box);
        candidate_scores.push_back(confidence);
    }

    // 步骤 2.4：NMS（非极大值抑制）去除同一块装甲板的重叠候选框
    std::vector<int> keep_indices;
    cv::dnn::NMSBoxes(
        candidate_boxes, candidate_scores, score_threshold_, nms_threshold_, keep_indices);

    std::vector<ArmorDetection> results;
    results.reserve(keep_indices.size());
    for (int idx : keep_indices) {
        results.push_back(candidates[idx]);
    }
    return results;
}

// ============================================================================
// 3. 辅助字符串转换与简洁可视化（与 trad_detector 保持同级别 UI）
// ============================================================================
std::string colorToString(ArmorColor color)
{
    switch (color) {
        case ArmorColor::BLUE:       return "BLUE";
        case ArmorColor::RED:        return "RED";
        case ArmorColor::EXTINGUISH: return "GRAY";
        case ArmorColor::PURPLE:     return "PURPLE";
    }
    return "UNKNOWN";
}

std::string numberToString(int number_id)
{
    static const char * kNames[] = {
        "Sentry", "1", "2", "3", "4", "5", "Outpost", "Base", "None"
    };
    if (number_id >= 0 && number_id < 9) {
        return kNames[number_id];
    }
    return "?";
}

void drawArmor(cv::Mat & image, const ArmorDetection & armor)
{
    // 1. 画出装甲板四边外框与对角线
    for (int i = 0; i < 4; ++i) {
        cv::line(image, armor.points[i], armor.points[(i + 1) % 4], cv::Scalar(255, 255, 0), 2, cv::LINE_AA);
    }
    cv::line(image, armor.points[0], armor.points[2], cv::Scalar(0, 80, 255), 1, cv::LINE_AA);
    cv::line(image, armor.points[1], armor.points[3], cv::Scalar(0, 80, 255), 1, cv::LINE_AA);

    // 2. 标出 4 个有序角点与编号（0:左上 → 1:右上 → 2:右下 → 3:左下）
    for (int i = 0; i < 4; ++i) {
        cv::circle(image, armor.points[i], 6, cv::Scalar(0, 0, 0), -1, cv::LINE_AA);
        cv::circle(image, armor.points[i], 4, cv::Scalar(0, 255, 255), -1, cv::LINE_AA);
        cv::Point text_pos(
            static_cast<int>(armor.points[i].x + 6),
            static_cast<int>(armor.points[i].y - 6));
        cv::putText(image, std::to_string(i), text_pos, cv::FONT_HERSHEY_SIMPLEX, 0.7,
                    cv::Scalar(0, 0, 0), 3, cv::LINE_AA);
        cv::putText(image, std::to_string(i), text_pos, cv::FONT_HERSHEY_SIMPLEX, 0.7,
                    cv::Scalar(0, 255, 255), 2, cv::LINE_AA);
    }

    // 3. 在框上方标注颜色、兵种与置信度
    std::string label = colorToString(armor.color) + " #" + numberToString(armor.number_id) +
                        " " + cv::format("%.2f", armor.confidence);
    cv::Point label_pos(armor.box.x, std::max(24, armor.box.y - 8));
    cv::putText(image, label, label_pos, cv::FONT_HERSHEY_SIMPLEX, 0.65,
                cv::Scalar(0, 0, 0), 3, cv::LINE_AA);
    cv::putText(image, label, label_pos, cv::FONT_HERSHEY_SIMPLEX, 0.65,
                cv::Scalar(0, 255, 0), 2, cv::LINE_AA);
}
