#pragma once

#include <array>
#include <string>
#include <vector>

#include <opencv2/core.hpp>
#include <openvino/openvino.hpp>

// 这个参考模型不只输出检测框，还输出装甲板的四个关键点
struct ArmorDetection
{
    std::array<cv::Point2f, 4> points;  // 左上、右上、右下、左下
    cv::Rect box;
    float confidence;
    int color_id;
    int number_id;
};

class ArmorDetector
{
public:
    explicit ArmorDetector(const std::string & model_path);
    std::vector<ArmorDetection> detect(const cv::Mat & image);

private:
    ov::Core core_;
    ov::CompiledModel model_;
    ov::InferRequest request_;
};

// 在图像上画检测框、关键点编号、类别和置信度
void draw_detections(cv::Mat & image, const std::vector<ArmorDetection> & detections);
