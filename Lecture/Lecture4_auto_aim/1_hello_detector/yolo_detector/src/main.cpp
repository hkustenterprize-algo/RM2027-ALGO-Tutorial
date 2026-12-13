#include "yolo_detector.hpp"

#include <iostream>
#include <string>

namespace
{
void printUsage(const char * prog)
{
    std::cout << "用法: " << prog << " [视频路径] [--model 模型.xml] [--conf 0.0-1.0]\n"
              << "默认模型: ../assets/yolov5.xml，默认视频: ../assets/video.avi，默认置信度阈值: 0.80\n"
              << "示例:\n"
              << "  " << prog << "\n"
              << "  " << prog << " --conf 0.90\n"
              << "  " << prog << " ../assets/video.avi\n";
}
}  // namespace

int main(int argc, char ** argv)
{
    std::string model_path = "../assets/yolov5.xml";
    std::string video_path = "../assets/video.avi";
    float score_threshold = 0.80f;

    for (int i = 1; i < argc; ++i) {
        std::string arg = argv[i];
        if (arg == "-h" || arg == "--help") {
            printUsage(argv[0]);
            return 0;
        }
        if (arg == "--model" && i + 1 < argc) {
            model_path = argv[++i];
        } else if (arg == "--conf" && i + 1 < argc) {
            score_threshold = std::stof(argv[++i]);
        } else if (!arg.empty() && arg[0] != '-') {
            video_path = arg;
        } else {
            std::cerr << "未知参数: " << arg << '\n';
            printUsage(argv[0]);
            return 1;
        }
    }

    try {
        // 1. 初始化 OpenVINO 四点 YOLOv5 检测器，并打开测试视频
        YoloDetector detector(model_path, score_threshold);
        cv::VideoCapture cap(video_path);
        if (!cap.isOpened()) {
            std::cerr << "无法打开视频: " << video_path
                      << "\n提示：请在 yolo_detector/ 目录下运行，或手动传入视频路径。\n";
            return 1;
        }

        cv::namedWindow("YOLOv5 armor - q: quit, space: pause", cv::WINDOW_NORMAL);
        cv::resizeWindow("YOLOv5 armor - q: quit, space: pause", 960, 768);

        // 2. 逐帧推理并画出检测框与 4 个有序角点
        cv::Mat frame;
        while (cap.read(frame)) {
            auto armors = detector.detect(frame);
            for (const auto & armor : armors) {
                drawArmor(frame, armor);
            }

            cv::imshow("YOLOv5 armor - q: quit, space: pause", frame);
            int key = cv::waitKey(1);
            if (key == 'q' || key == 27) {
                break;
            }
            if (key == ' ') {
                cv::waitKey(0);
            }
        }
        cv::destroyAllWindows();
    } catch (const std::exception & e) {
        std::cerr << "运行失败: " << e.what() << '\n';
        return 1;
    }

    return 0;
}
