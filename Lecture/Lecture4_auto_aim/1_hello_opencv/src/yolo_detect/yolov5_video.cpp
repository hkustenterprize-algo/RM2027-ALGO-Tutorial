#include <exception>
#include <iostream>

#include <opencv2/highgui.hpp>
#include <opencv2/videoio.hpp>

#include "armor_detector.hpp"

int main(int argc, char ** argv)
{
    if (argc != 3) {
        std::cerr << "用法: yolov5_video <模型.xml> <视频>\n";
        return 1;
    }
    try {
        // 1. 初始化装甲板检测器，并打开视频
        ArmorDetector detector(argv[1]);
        cv::VideoCapture video(argv[2]);
        if (!video.isOpened()) {
            std::cerr << "无法打开视频: " << argv[2] << '\n';
            return 1;
        }

        // 2. 每次读取一帧，用 YOLOv5 检测，再把结果画回原图
        cv::Mat frame;
        while (video.read(frame)) {
            std::vector<ArmorDetection> armors = detector.detect(frame);
            draw_detections(frame, armors);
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
    } catch (const std::exception & error) {
        std::cerr << "检测失败: " << error.what() << '\n';
        return 1;
    }
    return 0;
}
