#pragma once


#include<chrono>
#include<memory>
#include<functional>
#include<rclcpp/rclcpp.hpp>
#include "std_msgs/msg/string.hpp"
#include<std_msgs/msg/int32_multi_array.hpp>  
#include<sensor_msgs/msg/image.hpp>
#include <algorithm>
#include <array>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <limits>
#include <string>
#include <vector>
#include <cv_bridge/cv_bridge.hpp>
#include <sensor_msgs/image_encodings.hpp>

#include <opencv2/opencv.hpp>

#include "yolo_detector.hpp"

namespace RM2027
{
    struct RefinedArmor
    {
        ArmorDetection raw;                    // YOLO 原始检测结果
        std::array<cv::Point2f, 4> refined;    // 精修后 4 角点（0 TL -> 1 TR -> 2 BR -> 3 BL）
        cv::Rect roi_rect;                     // 该装甲板在去畸变全图上的裁剪 ROI
        bool is_refined = false;               // true=传统精修成功，false=已回退到 YOLO 原始点
        float mean_shift_px = 0.0f;            // 精修角点相对 YOLO 原始点的平均偏移（像素）
    };
    struct LocalLightbar
    {
        cv::Point2f top;
        cv::Point2f bottom;
        cv::Point2f center;
        float length = 0.0f;
        float width = 0.0f;
    };


    class AimDetectorNode: public rclcpp::Node
    {
        public:
        AimDetectorNode([[maybe_unused]] int argc, [[maybe_unused]] char ** argv);
        LocalLightbar extractLightbarFromRect(const cv::RotatedRect& rr, const cv::Point2f& offset);
        cv::Rect computeSafeRoi(const ArmorDetection& det, const cv::Size& frame_size);
        RefinedArmor refineArmorInRoi(const cv::Mat& undist_frame, const ArmorDetection& det);
        void drawComparisonAndZoom(cv::Mat& canvas, const cv::Mat& clean_undist,
                                  const std::vector<RefinedArmor>& armors);
        void process_image(const sensor_msgs::msg::Image& msg);


        private:
            bool show_gui_;
            cv::Mat K_,D_;
            cv::Mat map1_,map2_;
            std::string model_path_;
            std::string camera_yaml_;
            rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr sub_im_;
            rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr pub_;
            std::unique_ptr<YoloDetector> detector_;
    };
}

/*
void AimDetectorNode::process_image(const sensor_msgs::msg::Image::ConstSharedPtr msg)
{
    cv_bridge::CvImagePtr cv_ptr;
    try {
        cv_ptr = cv_bridge::toCvCopy(msg, sensor_msgs::image_encodings::BGR8);
    } catch (const cv_bridge::Exception & e) {
        RCLCPP_ERROR(get_logger(), "cv_bridge 异常：%s", e.what());
        return;
    }

    cv::Mat raw = cv_ptr->image;                  // 一帧 BGR 图

    cv::Mat undist;
    cv::remap(raw, undist, map1_, map2_, cv::INTER_LINEAR);

    auto detections = detector_->detect(undist);
    std::vector<RefinedArmor> results;
    for (const auto & det : detections) {
        results.push_back(refineArmorInRoi(undist, det));
    }

    cv::Mat vis = undist.clone();
    drawComparisonAndZoom(vis, undist, results);

    cv_bridge::CvImage out;
    out.header = msg->header;
    out.encoding = sensor_msgs::image_encodings::BGR8;
    out.image = vis;
    pub_->publish(*out.toImageMsg());
}
    */