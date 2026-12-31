#include <algorithm>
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

// 相机标定参数与小装甲板物理尺寸（单位：米）
struct Calibration
{
    cv::Mat camera_matrix;       // 3x3 相机内参矩阵 K
    cv::Mat distortion;          // 1x5 畸变系数 [k1, k2, p1, p2, k3]
    int width = 0;               // 标定对应的图像宽度
    int height = 0;              // 标定对应的图像高度
    double armor_width = 0.135;  // 小装甲板左右灯条中心间距（米）
    double armor_height = 0.055; // 灯条长度（米）
};

namespace
{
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

    cal.camera_matrix.convertTo(cal.camera_matrix, CV_64F);
    cal.distortion.convertTo(cal.distortion, CV_64F);

    if (cal.camera_matrix.rows != 3 || cal.camera_matrix.cols != 3 ||
        cal.camera_matrix.at<double>(0, 0) <= 0.0 ||
        cal.camera_matrix.at<double>(1, 1) <= 0.0) {
        throw std::runtime_error("标定文件中的 camera_matrix 无效（需为 3x3 且 fx, fy > 0）");
    }
    if (cal.distortion.empty()) {
        throw std::runtime_error("标定文件中的 distortion_coefficients 为空");
    }
    if (cal.width <= 0 || cal.height <= 0 ||
        cal.armor_width <= 0.0 || cal.armor_height <= 0.0) {
        throw std::runtime_error("标定文件中的图像分辨率或装甲板尺寸无效");
    }
    return cal;
}
}  // namespace

int main(int argc, char ** argv)
{
    std::string model_path = "../../Aim_L1/2_hello_detector/assets/yolov5.xml";
    std::string video_path = "../../Aim_L1/2_hello_detector/assets/video.avi";
    std::string config_path = "config/calibration.yaml";
    if (argc >= 2) { video_path = argv[1]; }

    try {
        YoloDetector detector(model_path);
        Calibration cal = loadCalibration(config_path);
        cv::VideoCapture video(video_path);
        if (!video.isOpened()) {
            std::cerr << "无法打开视频: " << video_path
                      << "\n提示：请在 1_hello_solver/ 目录下运行。\n";
            return 1;
        }

        const float ARMOR_WIDTH = static_cast<float>(cal.armor_width);      // 0.135 m
        const float LIGHTBAR_LENGTH = static_cast<float>(cal.armor_height); // 0.055 m

        // #### Task 01 ##########################################################
        // object_points 是装甲板局部坐标系下 4 个角点的 3D 物理坐标（单位：米）。
        // 坐标系定义：原点在装甲板中心，x 向右、y 向下、z 垂直装甲板平面（右手系）。
        // 请你取消注释并补全下面的 4 个 3D 点坐标：
        //
        // std::vector<cv::Point3f> object_points = {
        //     { , , 0.0f },  // 0: 左上
        //     { , , 0.0f },  // 1: 右上
        //     { , , 0.0f },  // 2: 右下
        //     { , , 0.0f },  // 3: 左下
        // };
        //
        // 提示：
        // - 四个点都在 z = 0 平面上，使用 ±ARMOR_WIDTH / 2.0f 与 ±LIGHTBAR_LENGTH / 2.0f 填写。
        // - 点序必须与检测器输出的 armor.points 一一对应（0 左上 -> 1 右上 -> 2 右下 -> 3 左下）。
        // #######################################################################
        std::vector<cv::Point3f> object_points;
        (void)ARMOR_WIDTH;
        (void)LIGHTBAR_LENGTH;

        cv::namedWindow("PnP Task - q: quit, space: pause", cv::WINDOW_NORMAL);
        cv::resizeWindow("PnP Task - q: quit, space: pause", 960, 768);

        cv::Mat frame;
        while (video.read(frame)) {
            if (frame.cols != cal.width || frame.rows != cal.height) {
                throw std::runtime_error("视频分辨率与标定文件不一致");
            }

            // 检测并画出装甲板框与 4 个带编号（0~3）的角点
            std::vector<ArmorDetection> armors = detector.detect(frame);
            for (const auto & a : armors) {
                drawArmor(frame, a);
            }

            for (const ArmorDetection & armor : armors) {
                // 跳过 1 号大装甲板与基地（本练习使用小装甲板尺寸）
                if (armor.number_id == 1 || armor.number_id == 7) {
                    continue;
                }

                // #### Task 02 ##################################################
                // image_points 是图像上检测到的 4 个 2D 像素角点。
                // 请从 armor.points 中按「0 左上 -> 1 右上 -> 2 右下 -> 3 左下」填入：
                //
                // std::vector<cv::Point2f> image_points = {
                //     , , ,
                // };
                // ###############################################################
                std::vector<cv::Point2f> image_points;

                // #### Task 03 ##################################################
                // 调用 cv::solvePnP 求解装甲板相对相机的位姿（rvec, tvec）。
                // 参数依次为：3D 物体点、2D 图像点、相机内参矩阵、畸变系数、输出 rvec、输出 tvec。
                // 完成 Task 03 时，取消下方 if 块内的注释并补全参数。
                // ###############################################################
                cv::Mat rvec, tvec;
                bool solved = false;
                if (!object_points.empty() && !image_points.empty()) {
                    // solved = cv::solvePnP( , , , , rvec, tvec);
                }

                // 以下姿态转换与重投影可视化已预置（填完 Task 01 ~ 03 后自动生效）
                double tx = 0.0, ty = 0.0, tz = 0.0;
                double rx = 0.0, ry = 0.0, rz = 0.0;
                double yaw = 0.0, pitch = 0.0, roll = 0.0;
                double reproj_err = 0.0;
                if (solved && tvec.at<double>(2) > 0) {
                    tx = tvec.at<double>(0);
                    ty = tvec.at<double>(1);
                    tz = tvec.at<double>(2);
                    rx = rvec.at<double>(0);
                    ry = rvec.at<double>(1);
                    rz = rvec.at<double>(2);

                    // 在 OpenCV 相机坐标系（X 右、Y 下、Z 前）下按内旋 Y-X-Z 分解欧拉角
                    cv::Mat rmat;
                    cv::Rodrigues(rvec, rmat);
                    yaw = std::atan2(rmat.at<double>(0, 2), rmat.at<double>(2, 2));
                    pitch = -std::asin(std::clamp(rmat.at<double>(1, 2), -1.0, 1.0));
                    roll = std::atan2(rmat.at<double>(1, 0), rmat.at<double>(1, 1));

                    std::vector<cv::Point2f> projected;
                    cv::projectPoints(
                        object_points, rvec, tvec, cal.camera_matrix, cal.distortion, projected);
                    for (size_t i = 0; i < projected.size(); ++i) {
                        reproj_err += cv::norm(projected[i] - image_points[i]);
                        cv::drawMarker(
                            frame, projected[i], cv::Scalar(0, 0, 255), cv::MARKER_CROSS, 14, 2);
                    }
                    reproj_err /= static_cast<double>(projected.size());

                    cv::drawFrameAxes(frame, cal.camera_matrix, cal.distortion, rvec, tvec, 0.05f);
                }

                cv::putText(
                    frame, cv::format("tvec (m):   x %.3f  y %.3f  z %.3f", tx, ty, tz),
                    {10, 35}, cv::FONT_HERSHEY_SIMPLEX, 0.75, {0, 255, 255}, 2);
                cv::putText(
                    frame, cv::format("rvec (rad): %.3f  %.3f  %.3f", rx, ry, rz),
                    {10, 70}, cv::FONT_HERSHEY_SIMPLEX, 0.75, {0, 255, 255}, 2);
                cv::putText(
                    frame, cv::format("euler (rad): yaw %.2f  pitch %.2f  roll %.2f", yaw, pitch, roll),
                    {10, 105}, cv::FONT_HERSHEY_SIMPLEX, 0.75, {0, 255, 255}, 2);
                cv::putText(
                    frame, cv::format("reproj err: %.2f px", reproj_err),
                    {10, 140}, cv::FONT_HERSHEY_SIMPLEX, 0.75, {0, 255, 255}, 2);

                break;  // 示例只展示第一块小装甲板
            }

            cv::imshow("PnP Task - q: quit, space: pause", frame);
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
        std::cerr << "运行失败: " << error.what() << '\n';
        return 1;
    }
    return 0;
}
