#include "armor_detector.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <string>

#include <opencv2/dnn.hpp>
#include <opencv2/imgproc.hpp>
#include <openvino/core/preprocess/pre_post_process.hpp>

namespace
{
constexpr int input_size = 640;
constexpr float confidence_threshold = 0.8F;
constexpr float nms_threshold = 0.3F;

float sigmoid(float value)
{
    if (value >= 0.0F) {
        return 1.0F / (1.0F + std::exp(-value));
    }
    float exp_value = std::exp(value);
    return exp_value / (1.0F + exp_value);
}
}

ArmorDetector::ArmorDetector(const std::string & model_path)
{
    // 1. 读取 OpenVINO 模型，并说明输入是 640×640 的 BGR 图像
    // 预处理负责将 BGR 转为 RGB，调整数据布局并归一化到 0～1

    // ov::Core 对象由OpenVINO 提供，用于读取和编译模型
    std::shared_ptr<ov::Model> network = core_.read_model(model_path);

    // ov::preprocess::PrePostProcessor 用于设置模型的输入预处理步骤
    ov::preprocess::PrePostProcessor preprocess(network);
    preprocess.input().tensor()
        .set_element_type(ov::element::u8)  // 设置输入张量的元素类型为 u8, 即每个像素用 8 位无符号整数表示
        .set_shape({1, input_size, input_size, 3}) // 设置输入张量的形状为 1×640×640×3
        .set_layout("NHWC") // 设置输入张量的布局为 NHWC，即批次（一次输入的图片数量）、高、宽、通道
        .set_color_format(ov::preprocess::ColorFormat::BGR); // 设置输入图像的颜色格式为 BGR
    preprocess.input().model().set_layout("NCHW"); // 设置模型输入的布局为 NCHW，即批次、通道、高、宽
    preprocess.input().preprocess()
        .convert_element_type(ov::element::f32)
        .convert_color(ov::preprocess::ColorFormat::RGB)
        .scale(255.0);
    model_ = core_.compile_model(preprocess.build(), "CPU");
    request_ = model_.create_infer_request();
}

std::vector<ArmorDetection> ArmorDetector::detect(const cv::Mat & image)
{
    if (image.empty() || image.type() != CV_8UC3) {
        throw std::runtime_error("检测器需要非空的 BGR8 图像");
    }

    // 2. 等比例缩放，在右侧或下方补黑边，避免拉伸装甲板
    // 参考模型使用左上角对齐，因此映射回原图时只需除以 scale
    double scale = std::min(
        static_cast<double>(input_size) / image.cols,
        static_cast<double>(input_size) / image.rows);
    int width = static_cast<int>(image.cols * scale);
    int height = static_cast<int>(image.rows * scale);
    if (width <= 0 || height <= 0) {
        throw std::runtime_error("输入图像尺寸不适合缩放");
    }
    cv::Mat input(input_size, input_size, CV_8UC3, cv::Scalar(0, 0, 0));
    cv::resize(image, input(cv::Rect(0, 0, width, height)), cv::Size(width, height));

    // 3. 执行推理，input 在 infer() 返回之前一直有效
    ov::Tensor input_tensor(ov::element::u8, {1, input_size, input_size, 3}, input.data);
    request_.set_input_tensor(input_tensor);
    request_.infer();
    ov::Tensor output = request_.get_output_tensor();
    ov::Shape shape = output.get_shape();
    if (shape.size() != 3 || shape[0] != 1 || shape[2] != 22 ||
        output.get_element_type() != ov::element::f32) {
        throw std::runtime_error("模型输出格式不匹配，需要参考目录中的装甲板 YOLOv5 模型");
    }

    // 4. 每行含四个角点、置信度、4 个颜色分数和 9 个数字分数
    // 模型原始角点顺序是左上、左下、右下、右上
    // 这里调整成左上、右上、右下、左下，后续 solvePnP 要保持同样的顺序
    std::vector<ArmorDetection> candidates;
    std::vector<cv::Rect> boxes;
    std::vector<float> scores;
    const float * data = output.data<const float>();
    for (size_t row = 0; row < shape[1]; ++row) {
        const float * values = data + row * shape[2];
        float confidence = sigmoid(values[8]);
        if (!std::isfinite(confidence) || confidence < confidence_threshold) {
            continue;
        }

        ArmorDetection armor{};
        armor.confidence = confidence;
        armor.color_id = static_cast<int>(std::max_element(values + 9, values + 13) - (values + 9));
        armor.number_id = static_cast<int>(std::max_element(values + 13, values + 22) - (values + 13));
        if (armor.number_id == 8) {
            continue;  // 参考模型中的 8 表示非装甲板
        }
        const int point_offsets[] = {0, 6, 4, 2};
        bool valid = true;
        for (size_t i = 0; i < armor.points.size(); ++i) {
            float x = static_cast<float>(values[point_offsets[i]] / scale);
            float y = static_cast<float>(values[point_offsets[i] + 1] / scale);
            if (!std::isfinite(x) || !std::isfinite(y) ||
                x < 0 || x >= image.cols || y < 0 || y >= image.rows) {
                valid = false;
                break;
            }
            armor.points[i] = cv::Point2f(x, y);
        }
        if (!valid) {
            continue;
        }
        std::vector<cv::Point2f> corners(armor.points.begin(), armor.points.end());
        armor.box = cv::boundingRect(corners);
        if (armor.box.width <= 1 || armor.box.height <= 1) {
            continue;
        }
        candidates.push_back(armor);
        boxes.push_back(armor.box);
        scores.push_back(confidence);
    }

    // 5. NMS 去掉高度重叠的重复检测框
    std::vector<int> indices;
    cv::dnn::NMSBoxes(boxes, scores, confidence_threshold, nms_threshold, indices);
    std::vector<ArmorDetection> results;
    for (int index : indices) {
        results.push_back(candidates[index]);
    }
    return results;
}

void draw_detections(cv::Mat & image, const std::vector<ArmorDetection> & detections)
{
    for (const ArmorDetection & armor : detections) {
        cv::rectangle(image, armor.box, cv::Scalar(0, 255, 0), 2);
        for (size_t i = 0; i < armor.points.size(); ++i) {
            cv::circle(image, armor.points[i], 4, cv::Scalar(0, 255, 255), -1);
            cv::putText(
                image, std::to_string(i), armor.points[i] + cv::Point2f(4, -4),
                cv::FONT_HERSHEY_SIMPLEX, 0.6, cv::Scalar(255, 0, 255), 2);
            cv::line(image, armor.points[i], armor.points[(i + 1) % 4], cv::Scalar(0, 255, 0), 2);
        }
        std::string label = "id:" + std::to_string(armor.number_id) +
            " color:" + std::to_string(armor.color_id) +
            " score:" + cv::format("%.2f", armor.confidence);
        cv::putText(
            image, label, cv::Point(armor.box.x, std::max(20, armor.box.y - 5)),
            cv::FONT_HERSHEY_SIMPLEX, 0.6, cv::Scalar(0, 255, 0), 2);
    }
}
