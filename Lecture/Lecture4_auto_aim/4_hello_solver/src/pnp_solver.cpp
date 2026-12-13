#include <cmath>
#include <exception>
#include <iostream>
#include <stdexcept>
#include <string>
#include <vector>

#include <opencv2/calib3d.hpp>
#include <opencv2/highgui.hpp>
#include <opencv2/imgproc.hpp>
#include <opencv2/videoio.hpp>

#include "yolo_detector.hpp"

// 相机标定参数与装甲板物理尺寸（单位：米）
struct Calibration
{
    cv::Mat camera_matrix;  // 3x3 相机内参矩阵 K
    cv::Mat distortion;     // 1x5 畸变系数 [k1, k2, p1, p2, k3]
    int width = 0;          // 标定对应的图像宽度
    int height = 0;         // 标定对应的图像高度
    double armor_width = 0.0;   // 小装甲板左右灯条中心间距（米）
    double armor_height = 0.0;  // 灯条长度（米）
};

namespace
{
void printUsage(const char * prog)
{
    std::cout << "用法: " << prog << " [视频路径] [--model 模型.xml] [--config 标定.yaml]\n"
              << "默认模型: ../1_hello_detector/assets/yolov5.xml\n"
              << "默认视频: ../1_hello_detector/assets/video.avi\n"
              << "默认标定: config/calibration.yaml\n"
              << "示例:\n"
              << "  " << prog << "\n"
              << "  " << prog << " ../1_hello_detector/assets/video.avi\n";
}

// 从 YAML 文件加载相机内参、畸变系数和装甲板物理尺寸
Calibration loadCalibration(const std::string & path)
{
    cv::FileStorage file(path, cv::FileStorage::READ);
    if (!file.isOpened()) {
        throw std::runtime_error("无法打开标定文件: " + path);
    }

    Calibration cal{};
    file["camera_matrix"] >> cal.camera_matrix;
    file["distortion_coefficients"] >> cal.distortion;
    file["image_width"] >> cal.width;
    file["image_height"] >> cal.height;
    file["armor_width_m"] >> cal.armor_width;
    file["armor_height_m"] >> cal.armor_height;

    size_t dist_count = cal.distortion.total();
    if (cal.camera_matrix.rows != 3 || cal.camera_matrix.cols != 3 ||
        cal.camera_matrix.channels() != 1 || cal.distortion.channels() != 1 ||
        (cal.distortion.rows != 1 && cal.distortion.cols != 1) ||
        (dist_count != 4 && dist_count != 5 && dist_count != 8 &&
         dist_count != 12 && dist_count != 14) ||
        !cv::checkRange(cal.camera_matrix) || !cv::checkRange(cal.distortion) ||
        cal.width <= 0 || cal.height <= 0 ||
        !std::isfinite(cal.armor_width) || cal.armor_width <= 0 ||
        !std::isfinite(cal.armor_height) || cal.armor_height <= 0) {
        throw std::runtime_error("标定文件中的相机矩阵、畸变系数、分辨率或装甲板尺寸无效");
    }

    cal.camera_matrix.convertTo(cal.camera_matrix, CV_64F);
    cal.distortion.convertTo(cal.distortion, CV_64F);
    if (cal.camera_matrix.at<double>(0, 0) <= 0 || cal.camera_matrix.at<double>(1, 1) <= 0) {
        throw std::runtime_error("相机焦距必须大于 0");
    }
    return cal;
}
}  // namespace

int main(int argc, char ** argv)
{
    std::string model_path = "../1_hello_detector/assets/yolov5.xml";
    std::string video_path = "../1_hello_detector/assets/video.avi";
    std::string config_path = "config/calibration.yaml";

    // 兼容位置参数（3 参数旧用法）与可选命名参数（0 参数直接运行）
    if (argc == 4 && argv[1][0] != '-' && argv[2][0] != '-' && argv[3][0] != '-') {
        model_path = argv[1];
        video_path = argv[2];
        config_path = argv[3];
    } else {
        for (int i = 1; i < argc; ++i) {
            std::string arg = argv[i];
            if (arg == "-h" || arg == "--help") {
                printUsage(argv[0]);
                return 0;
            }
            if (arg == "--model" && i + 1 < argc) {
                model_path = argv[++i];
            } else if (arg == "--config" && i + 1 < argc) {
                config_path = argv[++i];
            } else if (!arg.empty() && arg[0] != '-') {
                video_path = arg;
            } else {
                std::cerr << "未知参数: " << arg << '\n';
                printUsage(argv[0]);
                return 1;
            }
        }
    }

    try {
        // 1. 初始化 YOLOv5 检测器、读取相机标定参数与测试视频
        YoloDetector detector(model_path);
        Calibration cal = loadCalibration(config_path);
        cv::VideoCapture video(video_path);
        if (!video.isOpened()) {
            std::cerr << "无法打开视频: " << video_path
                      << "\n提示：请在 2_hello_solver/ 目录下运行，或手动传入视频路径。\n";
            return 1;
        }

        // 2. 定义装甲板自身坐标系下的 4 个 3D 角点（单位：米）
        //    原点在装甲板中心，x 向右、y 向下、z 垂直装甲板平面
        //    点序严格对应检测器输出：0 左上 -> 1 右上 -> 2 右下 -> 3 左下
        float half_w = static_cast<float>(cal.armor_width * 0.5);
        float half_h = static_cast<float>(cal.armor_height * 0.5);
        std::vector<cv::Point3f> object_points = {
            {-half_w, -half_h, 0.0f},  // 0: 左上
            { half_w, -half_h, 0.0f},  // 1: 右上
            { half_w,  half_h, 0.0f},  // 2: 右下
            {-half_w,  half_h, 0.0f},  // 3: 左下
        };

        cv::namedWindow("PnP debug - q: quit, space: pause", cv::WINDOW_NORMAL);
        cv::resizeWindow("PnP debug - q: quit, space: pause", 960, 768);

        cv::Mat frame;
        bool reported_pose = false;
        while (video.read(frame)) {
            // 标定内参与图像分辨率强绑定，避免拿错误分辨率直接解算
            if (frame.cols != cal.width || frame.rows != cal.height) {
                throw std::runtime_error("视频分辨率与标定文件不一致，请使用对应的标定参数");
            }

            // 3. 检测并绘制所有装甲板的框与 4 个有序角点
            std::vector<ArmorDetection> armors = detector.detect(frame);
            for (const auto & a : armors) {
                drawArmor(frame, a);
            }

            bool pose_drawn = false;
            bool skipped_size = false;
            for (const ArmorDetection & armor : armors) {
                // 1 号大装甲板与基地不使用这里的小装甲板尺寸，跳过
                if (armor.number_id == 1 || armor.number_id == 7) {
                    skipped_size = true;
                    continue;
                }

                std::vector<cv::Point2f> image_points(armor.points.begin(), armor.points.end());
                if (!cv::isContourConvex(image_points) ||
                    std::abs(cv::contourArea(image_points)) < 4.0) {
                    continue;
                }

                // 4. 调用 solvePnP 求解装甲板相对相机坐标系的位姿
                //    rvec: 旋转向量（轴角，弧度）；tvec: 装甲板中心在相机坐标系下的位置（米）
                cv::Mat rvec, tvec;
                bool solved = cv::solvePnP(
                    object_points, image_points, cal.camera_matrix, cal.distortion,
                    rvec, tvec, false, cv::SOLVEPNP_ITERATIVE);
                if (!solved || !cv::checkRange(rvec) || !cv::checkRange(tvec) ||
                    tvec.at<double>(2) <= 0) {
                    continue;
                }

                // 5. 重投影校验：将 3D 角点投影回图像，与检测角点计算平均像素误差
                //    黄点为检测角点，红叉为重投影角点
                std::vector<cv::Point2f> projected;
                cv::projectPoints(
                    object_points, rvec, tvec, cal.camera_matrix, cal.distortion, projected);
                double error = 0.0;
                for (size_t i = 0; i < projected.size(); ++i) {
                    error += cv::norm(projected[i] - image_points[i]);
                    cv::drawMarker(
                        frame, projected[i], cv::Scalar(0, 0, 255), cv::MARKER_CROSS, 14, 2);
                }
                error /= static_cast<double>(projected.size());

                // 6. 绘制装甲板三维坐标轴（红 X / 绿 Y / 蓝 Z）并叠加位姿文本
                cv::drawFrameAxes(frame, cal.camera_matrix, cal.distortion, rvec, tvec, 0.05f);
                cv::putText(
                    frame,
                    cv::format(
                        "tvec (m): x %.3f  y %.3f  z %.3f",
                        tvec.at<double>(0), tvec.at<double>(1), tvec.at<double>(2)),
                    {10, 30}, cv::FONT_HERSHEY_SIMPLEX, 0.7, {0, 255, 255}, 2);
                cv::putText(
                    frame,
                    cv::format(
                        "rvec (rad): %.3f  %.3f  %.3f",
                        rvec.at<double>(0), rvec.at<double>(1), rvec.at<double>(2)),
                    {10, 60}, cv::FONT_HERSHEY_SIMPLEX, 0.7, {0, 255, 255}, 2);
                cv::putText(
                    frame, cv::format("reprojection: %.2f px", error),
                    {10, 90}, cv::FONT_HERSHEY_SIMPLEX, 0.7, {0, 255, 255}, 2);

                if (!reported_pose) {
                    std::cout << "首次位姿: z=" << tvec.at<double>(2)
                              << " m, 重投影误差=" << error << " px" << std::endl;
                    reported_pose = true;
                }
                pose_drawn = true;
                break;  // 示例只展示第一块有效小装甲板的位姿
            }

            if (!pose_drawn) {
                const char * msg = skipped_size
                    ? "No pose: large/base armor size not configured"
                    : "No valid pose";
                cv::putText(frame, msg, {10, 30}, cv::FONT_HERSHEY_SIMPLEX, 0.7, {0, 165, 255}, 2);
            }

            // q 或 Esc 退出，空格暂停，按任意键继续
            cv::imshow("PnP debug - q: quit, space: pause", frame);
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
        std::cerr << "PnP 示例运行失败: " << error.what() << '\n';
        return 1;
    }
    return 0;
}
