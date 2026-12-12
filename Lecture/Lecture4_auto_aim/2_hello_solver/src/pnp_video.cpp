#include <cmath>
#include <exception>
#include <iostream>
#include <stdexcept>
#include <vector>

#include <opencv2/calib3d.hpp>
#include <opencv2/highgui.hpp>
#include <opencv2/imgproc.hpp>
#include <opencv2/videoio.hpp>

#include "armor_detector.hpp"

struct Calibration
{
    cv::Mat camera_matrix;
    cv::Mat distortion;
    int width;
    int height;
    double armor_width;
    double armor_height;
};

Calibration load_calibration(const char * path)
{
    cv::FileStorage file(path, cv::FileStorage::READ);
    if (!file.isOpened()) {
        throw std::runtime_error(std::string("无法打开标定文件: ") + path);
    }

    Calibration calibration{};
    file["camera_matrix"] >> calibration.camera_matrix;
    file["distortion_coefficients"] >> calibration.distortion;
    file["image_width"] >> calibration.width;
    file["image_height"] >> calibration.height;
    file["armor_width_m"] >> calibration.armor_width;
    file["armor_height_m"] >> calibration.armor_height;

    // PnP 需要有效的相机内参、畸变系数和实际目标尺寸
    size_t distortion_count = calibration.distortion.total();
    if (calibration.camera_matrix.rows != 3 || calibration.camera_matrix.cols != 3 ||
        calibration.camera_matrix.channels() != 1 || calibration.distortion.channels() != 1 ||
        (calibration.distortion.rows != 1 && calibration.distortion.cols != 1) ||
        (distortion_count != 4 && distortion_count != 5 && distortion_count != 8 &&
         distortion_count != 12 && distortion_count != 14) ||
        !cv::checkRange(calibration.camera_matrix) || !cv::checkRange(calibration.distortion) ||
        calibration.width <= 0 || calibration.height <= 0 ||
        !std::isfinite(calibration.armor_width) || calibration.armor_width <= 0 ||
        !std::isfinite(calibration.armor_height) || calibration.armor_height <= 0) {
        throw std::runtime_error("标定文件中的相机矩阵、畸变系数、分辨率或装甲板尺寸无效");
    }
    calibration.camera_matrix.convertTo(calibration.camera_matrix, CV_64F);
    calibration.distortion.convertTo(calibration.distortion, CV_64F);
    if (calibration.camera_matrix.at<double>(0, 0) <= 0 ||
        calibration.camera_matrix.at<double>(1, 1) <= 0) {
        throw std::runtime_error("相机焦距必须大于 0");
    }
    return calibration;
}

int main(int argc, char ** argv)
{
    if (argc != 4) {
        std::cerr << "用法: pnp_video <模型.xml> <视频> <标定.yaml>\n";
        return 1;
    }
    try {
        // 1. 读取检测模型、标定参数和视频
        ArmorDetector detector(argv[1]);
        Calibration calibration = load_calibration(argv[3]);
        cv::VideoCapture video(argv[2]);
        if (!video.isOpened()) {
            std::cerr << "无法打开视频: " << argv[2] << '\n';
            return 1;
        }
        std::cout << "提示: 位姿只在相机标定和目标尺寸与视频一致时有实际意义\n";

        // 2. 创建装甲板坐标系中的四个三维点，单位为米
        // 原点在中心，x 向右、y 向下，四点位于 z=0 的平面
        // 顺序必须与检测器的左上、右上、右下、左下一一对应
        float half_width = static_cast<float>(calibration.armor_width / 2);
        float half_height = static_cast<float>(calibration.armor_height / 2);
        std::vector<cv::Point3f> object_points{
            {-half_width, -half_height, 0},
            {half_width, -half_height, 0},
            {half_width, half_height, 0},
            {-half_width, half_height, 0}
        };

        cv::Mat frame;
        bool reported_pose = false;
        while (video.read(frame)) {
            // 标定内参与图像尺寸绑定，避免拿错误分辨率直接解算
            if (frame.cols != calibration.width || frame.rows != calibration.height) {
                throw std::runtime_error("视频分辨率与标定文件不一致，请使用对应的标定参数");
            }

            // 3. 检测并绘制所有装甲板的框与四个角点
            std::vector<ArmorDetection> armors = detector.detect(frame);
            draw_detections(frame, armors);
            bool pose_drawn = false;
            bool skipped_size = false;
            for (const ArmorDetection & armor : armors) {
                // 参考模型的 1 号大装甲板及基地不使用这里的小装甲板尺寸
                if (armor.number_id == 1 || armor.number_id == 7) {
                    skipped_size = true;
                    continue;
                }
                std::vector<cv::Point2f> image_points(armor.points.begin(), armor.points.end());
                if (!cv::isContourConvex(image_points) ||
                    std::abs(cv::contourArea(image_points)) < 4.0) {
                    continue;
                }

                // 4. 四组 3D/2D 对应点与相机参数一起输入 solvePnP
                // rvec 是旋转向量，tvec 是装甲板中心在相机坐标系下的位置
                cv::Mat rvec, tvec;
                bool solved = cv::solvePnP(
                    object_points, image_points, calibration.camera_matrix,
                    calibration.distortion, rvec, tvec, false, cv::SOLVEPNP_ITERATIVE);
                if (!solved || !cv::checkRange(rvec) || !cv::checkRange(tvec) ||
                    tvec.at<double>(2) <= 0) {
                    continue;
                }

                // 5. 将三维点重新投影回图像，与检测角点比较
                // 黄色点是检测结果，红色叉是重投影结果
                std::vector<cv::Point2f> projected;
                cv::projectPoints(
                    object_points, rvec, tvec, calibration.camera_matrix,
                    calibration.distortion, projected);
                double error = 0.0;
                for (size_t i = 0; i < projected.size(); ++i) {
                    error += cv::norm(projected[i] - image_points[i]);
                    cv::drawMarker(
                        frame, projected[i], cv::Scalar(0, 0, 255), cv::MARKER_CROSS, 14, 2);
                }
                error /= projected.size();
                cv::drawFrameAxes(
                    frame, calibration.camera_matrix, calibration.distortion, rvec, tvec, 0.05F);
                cv::putText(
                    frame, cv::format("tvec (m): x %.3f  y %.3f  z %.3f",
                    tvec.at<double>(0), tvec.at<double>(1), tvec.at<double>(2)),
                    {10, 30}, cv::FONT_HERSHEY_SIMPLEX, 0.7, {0, 255, 255}, 2);
                cv::putText(
                    frame, cv::format("rvec (rad): %.3f  %.3f  %.3f",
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
                break;  // 示例只展示一个小装甲板的位姿
            }
            if (!pose_drawn) {
                const char * message = skipped_size ?
                    "No pose: large/base armor size not configured" : "No valid pose";
                cv::putText(frame, message, {10, 30}, cv::FONT_HERSHEY_SIMPLEX, 0.7, {0, 165, 255}, 2);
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
