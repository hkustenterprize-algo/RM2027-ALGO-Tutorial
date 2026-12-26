#include "armor_detector.hpp"

#include <algorithm>
#include <cctype>
#include <filesystem>
#include <iomanip>
#include <iostream>
#include <string>

namespace fs = std::filesystem;

namespace
{
// 根据文件扩展名判断输入是视频还是单张图片
bool isVideoPath(const std::string & path)
{
    std::string ext = fs::path(path).extension().string();
    std::transform(ext.begin(), ext.end(), ext.begin(), [](unsigned char c) {
        return static_cast<char>(std::tolower(c));
    });
    return ext == ".avi" || ext == ".mp4" || ext == ".mkv" || ext == ".mov";
}

const char * colorName(ArmorColor color)
{
    return (color == ArmorColor::RED) ? "RED" : "BLUE";
}

// 在终端打印当前帧的候选灯条数、配对装甲板数以及 4 个有序角点像素坐标
void printDetections(
    const std::vector<Lightbar> & lightbars,
    const std::vector<Armor> & armors)
{
    std::cout << "候选灯条: " << lightbars.size()
              << " 条，配对装甲板: " << armors.size() << " 块\n";

    if (armors.empty()) {
        std::cout << "未检测到装甲板（可以尝试用 --thresh 调整二值化阈值）。\n";
        return;
    }

    const char * labels[4] = {"左上 (TL)", "右上 (TR)", "右下 (BR)", "左下 (BL)"};
    std::cout << std::fixed << std::setprecision(1);
    for (size_t idx = 0; idx < armors.size(); ++idx) {
        const auto & armor = armors[idx];
        std::cout << "Armor #" << idx << " (" << colorName(armor.color) << "):\n";
        for (int k = 0; k < 4; ++k) {
            std::cout << "  [" << k << "] " << labels[k] << ": ("
                      << armor.corners[k].x << ", " << armor.corners[k].y << ")\n";
        }
    }
}

void printUsage(const char * prog)
{
    std::cout << "用法: " << prog << " [图片或视频路径] [--thresh 0-255] [--save 输出目录]\n"
              << "默认读取 ../assets/armor_front.jpg，默认二值化阈值 180\n"
              << "示例:\n"
              << "  " << prog << "\n"
              << "  " << prog << " ../assets/armor_tilted.jpg\n"
              << "  " << prog << " ../assets/armor_front.jpg --thresh 200 --save output\n"
              << "  " << prog << " ../assets/video.avi\n";
}
}  // namespace

void drawResult(
    cv::Mat & canvas,
    const std::vector<Lightbar> & lightbars,
    const std::vector<Armor> & armors)
{
    // 1. 画出所有通过几何筛选的候选灯条（绿色旋转矩形）
    for (const auto & lb : lightbars) {
        cv::Point2f pts[4];
        lb.rect.points(pts);
        for (int i = 0; i < 4; ++i) {
            cv::line(canvas, pts[i], pts[(i + 1) % 4], cv::Scalar(0, 255, 0), 2, cv::LINE_AA);
        }
    }

    // 2. 画出配对后的装甲板四点、外框与对角线，并标注 0~3 点序
    for (const auto & armor : armors) {
        const auto & c = armor.corners;
        for (int i = 0; i < 4; ++i) {
            cv::line(canvas, c[i], c[(i + 1) % 4], cv::Scalar(255, 255, 0), 2, cv::LINE_AA);
        }
        cv::line(canvas, c[0], c[2], cv::Scalar(0, 80, 255), 1, cv::LINE_AA);
        cv::line(canvas, c[1], c[3], cv::Scalar(0, 80, 255), 1, cv::LINE_AA);

        // 错开 4 个标签的文字偏移，避免遮挡灯条
        const cv::Point2f offsets[4] = {
            {-52.0f, -10.0f}, // 0: 左上
            {12.0f, -10.0f},  // 1: 右上
            {12.0f, 24.0f},   // 2: 右下
            {-52.0f, 24.0f},  // 3: 左下
        };
        for (int i = 0; i < 4; ++i) {
            cv::circle(canvas, c[i], 6, cv::Scalar(0, 0, 0), -1, cv::LINE_AA);
            cv::circle(canvas, c[i], 4, cv::Scalar(0, 255, 255), -1, cv::LINE_AA);
            std::string tag = std::to_string(i);
            cv::Point text_pos(
                static_cast<int>(c[i].x + offsets[i].x),
                static_cast<int>(c[i].y + offsets[i].y));
            cv::putText(canvas, tag, text_pos, cv::FONT_HERSHEY_SIMPLEX, 0.9,
                        cv::Scalar(0, 0, 0), 4, cv::LINE_AA);
            cv::putText(canvas, tag, text_pos, cv::FONT_HERSHEY_SIMPLEX, 0.9,
                        cv::Scalar(0, 255, 255), 2, cv::LINE_AA);
        }
    }

    // 3. 左上角显示统计信息与点序图例
    std::string summary =
        "Lightbars: " + std::to_string(lightbars.size()) +
        " | Armors: " + std::to_string(armors.size());
    std::string legend = "Keypoint order: 0(TL) -> 1(TR) -> 2(BR) -> 3(BL)";
    cv::putText(canvas, summary, cv::Point(20, 40), cv::FONT_HERSHEY_SIMPLEX, 0.9,
                cv::Scalar(0, 0, 0), 4, cv::LINE_AA);
    cv::putText(canvas, summary, cv::Point(20, 40), cv::FONT_HERSHEY_SIMPLEX, 0.9,
                cv::Scalar(0, 255, 0), 2, cv::LINE_AA);
    cv::putText(canvas, legend, cv::Point(20, 78), cv::FONT_HERSHEY_SIMPLEX, 0.75,
                cv::Scalar(0, 0, 0), 4, cv::LINE_AA);
    cv::putText(canvas, legend, cv::Point(20, 78), cv::FONT_HERSHEY_SIMPLEX, 0.75,
                cv::Scalar(255, 255, 255), 2, cv::LINE_AA);
}

int main(int argc, char ** argv)
{
    std::string input_path = "../assets/armor_front.jpg";
    int binary_thresh = 180;
    std::string save_dir;

    // 解析命令行参数：[图片或视频路径] [--thresh N] [--save DIR]
    for (int i = 1; i < argc; ++i) {
        std::string arg = argv[i];
        if (arg == "-h" || arg == "--help") {
            printUsage(argv[0]);
            return 0;
        }
        if (arg == "--thresh" && i + 1 < argc) {
            binary_thresh = std::stoi(argv[++i]);
        } else if (arg == "--save" && i + 1 < argc) {
            save_dir = argv[++i];
        } else if (!arg.empty() && arg[0] != '-') {
            input_path = arg;
        } else {
            std::cerr << "未知参数: " << arg << '\n';
            printUsage(argv[0]);
            return 1;
        }
    }

    // ========================================================================
    // 视频模式：逐帧跑「二值化 → 找灯条 → 配对装甲板」并实时可视化
    // ========================================================================
    if (isVideoPath(input_path)) {
        cv::VideoCapture cap(input_path);
        if (!cap.isOpened()) {
            std::cerr << "无法打开视频: " << input_path << '\n';
            return 1;
        }

        if (!save_dir.empty()) {
            // 无头统计模式（适合纯 SSH 终端）：统计整段视频检出帧数并保存样本帧
            fs::create_directories(save_dir);
            int total_frames = 0;
            int detected_frames = 0;
            bool saved_sample = false;
            cv::Mat frame;
            while (cap.read(frame)) {
                ++total_frames;
                cv::Mat binary = binarizeImage(frame, binary_thresh);
                auto lightbars = findLightbars(frame, binary);
                auto armors = matchLightbars(lightbars);
                if (!armors.empty()) {
                    ++detected_frames;
                    if (!saved_sample && total_frames >= 50) {
                        cv::Mat vis = frame.clone();
                        drawResult(vis, lightbars, armors);
                        cv::imwrite((fs::path(save_dir) / "video_sample_binary.jpg").string(), binary);
                        cv::imwrite((fs::path(save_dir) / "video_sample_result.jpg").string(), vis);
                        saved_sample = true;
                    }
                }
            }
            std::cout << "视频遍历完成: 共 " << total_frames << " 帧，检出装甲板 "
                      << detected_frames << " 帧\n";
            return 0;
        }

        cv::namedWindow("binary", cv::WINDOW_NORMAL);
        cv::namedWindow("result - q: quit, space: pause", cv::WINDOW_NORMAL);
        cv::resizeWindow("binary", 640, 512);
        cv::resizeWindow("result - q: quit, space: pause", 960, 768);

        cv::Mat frame;
        while (cap.read(frame)) {
            cv::Mat binary = binarizeImage(frame, binary_thresh);
            auto lightbars = findLightbars(frame, binary);
            auto armors = matchLightbars(lightbars);

            cv::Mat vis = frame.clone();
            drawResult(vis, lightbars, armors);

            if (!binary.empty()) {
                cv::imshow("binary", binary);
            }
            cv::imshow("result - q: quit, space: pause", vis);

            int key = cv::waitKey(15);
            if (key == 'q' || key == 27) {
                break;
            }
            if (key == ' ') {
                cv::waitKey(0);
            }
        }
        cv::destroyAllWindows();
        return 0;
    }

    // ========================================================================
    // 单图模式：跑一遍完整流水线，同时展示二值图和最终角点提取结果
    // ========================================================================
    cv::Mat img = cv::imread(input_path);
    if (img.empty()) {
        std::cerr << "读取图片失败: " << input_path
                  << "\n提示：请在 trad_detector/ 目录下运行，或手动传入图片路径。\n";
        return 1;
    }

    cv::Mat binary = binarizeImage(img, binary_thresh);
    auto lightbars = findLightbars(img, binary);
    auto armors = matchLightbars(lightbars);
    printDetections(lightbars, armors);

    cv::Mat vis = img.clone();
    drawResult(vis, lightbars, armors);

    if (!save_dir.empty()) {
        fs::create_directories(save_dir);
        if (!binary.empty()) {
            cv::imwrite((fs::path(save_dir) / "binary.jpg").string(), binary);
        }
        cv::imwrite((fs::path(save_dir) / "result.jpg").string(), vis);
        std::cout << "已保存可视化结果到: " << save_dir << "/\n";
        return 0;
    }

    if (!binary.empty()) {
        cv::namedWindow("binary", cv::WINDOW_NORMAL);
        cv::resizeWindow("binary", 640, 512);
        cv::imshow("binary", binary);
    }
    cv::namedWindow("armor keypoints", cv::WINDOW_NORMAL);
    cv::resizeWindow("armor keypoints", 960, 768);
    cv::imshow("armor keypoints", vis);

    std::cout << "按任意键关闭窗口...\n";
    cv::waitKey(0);
    cv::destroyAllWindows();
    return 0;
}
