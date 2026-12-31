// ============================================================================
// Aim T1 课后作业 Part 1：离线棋盘格标定与去畸变
//
// 目标：
//   读取 assets/calib_imgs/ 下 10 张带明显桶形畸变的 9x7 棋盘格照片
//   （8x6 个内角点，每格物理边长 25 mm），依次完成 Task 01 ~ Task 03：
//     - Task 01：检测每张图的 8x6 棋盘格内角点并做亚像素精修
//     - Task 02：调用 cv::calibrateCamera 反解相机内参 K 与畸变系数 D
//     - Task 03：调用 cv::undistort 对原图去畸变（Bonus 可选 initUndistortRectifyMap + remap），
//                生成左右拼接对比图 output/undistort_compare.png
//
// 编译与运行（在 Homework/aim_hw1/ 目录下）：
//   cmake -B build && cmake --build build -j
//   ./build/calib_task
// ============================================================================

#include <cmath>
#include <cstdio>
#include <iomanip>
#include <iostream>
#include <string>
#include <vector>

#include <opencv2/opencv.hpp>

int main(int argc, char **argv)
{
    bool show_gui = true;
    for (int i = 1; i < argc; ++i)
    {
        if (std::string(argv[i]) == "--no-gui")
            show_gui = false;
    }

    const cv::Size board_size(8, 6);  // 内角点数：横向 8 个，纵向 6 个
    const float square_size = 0.025f; // 单个黑白格物理边长：25 mm = 0.025 m
    const int num_images = 10;

    // 预先构造单张棋盘格在自身坐标系（z = 0）下的 48 个 3D 角点模板
    std::vector<cv::Point3f> obj_template;
    obj_template.reserve(board_size.area());
    for (int r = 0; r < board_size.height; ++r)
    {
        for (int c = 0; c < board_size.width; ++c)
        {
            obj_template.emplace_back(c * square_size, r * square_size, 0.0f);
        }
    }

    std::vector<std::vector<cv::Point3f>> object_points;
    std::vector<std::vector<cv::Point2f>> image_points;
    cv::Size image_size;
    cv::Mat sample_distorted;

    // ------------------------------------------------------------------------
    // TODO(student) Task 01：读取 10 张标定图，检测 8x6 棋盘格内角点并做亚像素精修
    //
    // 提示：
    //   1) 路径格式：char buf[256]; snprintf(buf, sizeof(buf), "assets/calib_imgs/calib_%02d.png", i);
    //   2) 用 cv::imread 读图，cv::cvtColor(..., cv::COLOR_BGR2GRAY) 转灰度；
    //   3) 调用 cv::findChessboardCorners(gray, board_size, corners) 检测角点；
    //   4) 若检测成功，调用 cv::cornerSubPix(gray, corners, cv::Size(11, 11), cv::Size(-1, -1),
    //      cv::TermCriteria(cv::TermCriteria::EPS + cv::TermCriteria::MAX_ITER, 30, 0.001))；
    //   5) 把 obj_template 压入 object_points，把 corners 压入 image_points；
    //   6) 记录 image_size = img.size()，并把第 0 张图深拷贝到 sample_distorted（用于 Task 03 对比）。
    // ------------------------------------------------------------------------
    for (int i = 0; i < num_images; ++i)
    {
        char buf[256];
        std::snprintf(buf, sizeof(buf), "assets/calib_imgs/calib_%02d.png", i);
        cv::Mat img = cv::imread(buf);
        if (img.empty())
        {
            std::cerr << "[ERROR] 无法读取标定图：" << buf
                      << "（请在 Homework/aim_hw1/ 目录下运行）\n";
            return -1;
        }
        if (i == 7)
        {
            image_size = img.size();
            sample_distorted = img.clone();
        }
        // 在此补全灰度转换、findChessboardCorners、cornerSubPix 与结果存入...
        cv::Mat gray_img;
        cv::cvtColor(img, gray_img, cv::COLOR_BGR2GRAY);
        std::vector<cv::Point2f> corners;
        bool find = cv::findChessboardCorners(gray_img, board_size, corners);
        if (find)
        {
            cv::cornerSubPix(gray_img, corners, cv::Size(11, 11), cv::Size(-1, -1),
                             cv::TermCriteria(cv::TermCriteria::EPS + cv::TermCriteria::MAX_ITER, 30, 0.001));
            object_points.push_back(obj_template);
            image_points.push_back(corners);
        }
    }

    std::cout << "[Info] 成功检测到棋盘格的图像数：" << image_points.size()
              << " / " << num_images << "\n";

    // ------------------------------------------------------------------------
    // TODO(student) Task 02：调用 cv::calibrateCamera 求解相机内参 K 与畸变系数 D
    //
    // 提示：
    //   1) 定义 cv::Mat K, D; std::vector<cv::Mat> rvecs, tvecs;
    //   2) double rms = cv::calibrateCamera(object_points, image_points, image_size,
    //                                       K, D, rvecs, tvecs);
    //   3) 将标定结果保存到 output/calib_result.yaml（可选加分，下面框架已写好打印与自动验收）。
    // ------------------------------------------------------------------------
    cv::Mat K = cv::Mat::eye(3, 3, CV_64F);
    cv::Mat D = cv::Mat::zeros(1, 5, CV_64F);
    double rms = 999.0;
    std::vector<cv::Mat> rvecs, tvecs;
    if (image_points.size() >= 3)
    {
        // 在此调用 cv::calibrateCamera(...) 更新 K, D, rms...
        rms = cv::calibrateCamera(object_points, image_points, image_size, K, D, rvecs, tvecs);
        cv::FileStorage para("output/calib_result.yaml", cv::FileStorage::WRITE);
        para << "image_width" << image_size.width;
        para << "image_height" << image_size.height;
        para << "camera_matrix" << K;
        para << "distortion_coefficients" << D;
        para << "rms" << rms;
        para.release();
    }

    std::cout << std::fixed << std::setprecision(4);
    std::cout << "[Result] RMS 重投影误差 = " << rms << " px\n";
    std::cout << "  K = [\n"
              << K << "\n  ]\n";
    std::cout << "  D = " << D << "\n";

    // ------------------------------------------------------------------------
    // TODO(student) Task 03：使用标定得到的 K, D 对 sample_distorted 做去畸变
    //
    // 基础实现（推荐，直接调用 OpenCV 接口 1 行搞定）：
    //   cv::undistort(sample_distorted, undistorted, K, D);
    //
    // Bonus 进阶（视频流高频去畸变提速写法）：
    //   先用 cv::initUndistortRectifyMap(K, D, cv::Mat(), K, image_size, CV_16SC2, map1, map2)
    //   预计算映射表，再用 cv::remap(sample_distorted, undistorted, map1, map2, cv::INTER_LINEAR)。
    // ------------------------------------------------------------------------
    cv::Mat undistorted = sample_distorted.clone();
    // 在此调用 cv::undistort(sample_distorted, undistorted, K, D); 更新 undistorted...
    // cv::undistort(sample_distorted, undistorted, K, D);

    cv::Mat map1, map2;
    cv::initUndistortRectifyMap(K, D, cv::Mat(), K, image_size, CV_16SC2, map1, map2);
    cv::remap(sample_distorted, undistorted, map1, map2, cv::INTER_LINEAR);

    // 拼出「左：原图（明显桶形弯曲） | 右：去畸变后（棋盘格边缘笔直）」对比图并保存
    cv::Mat left_vis = sample_distorted.clone();
    cv::Mat right_vis = undistorted.clone();
    // 画两条浅红色水平参考直线，方便肉眼对比去畸变前后棋盘格边缘是否变直
    cv::line(left_vis, {0, 120}, {image_size.width, 120}, {60, 60, 230}, 1);
    cv::line(left_vis, {0, 480}, {image_size.width, 480}, {60, 60, 230}, 1);
    cv::line(right_vis, {0, 120}, {image_size.width, 120}, {60, 60, 230}, 1);
    cv::line(right_vis, {0, 480}, {image_size.width, 480}, {60, 60, 230}, 1);
    cv::putText(left_vis, "Distorted (Original)", {20, 36}, cv::FONT_HERSHEY_SIMPLEX, 0.9, {0, 220, 255}, 2);
    cv::putText(right_vis, "Undistorted", {20, 36}, cv::FONT_HERSHEY_SIMPLEX, 0.9, {80, 255, 120}, 2);

    cv::Mat compare;
    cv::hconcat(left_vis, right_vis, compare);
    cv::imwrite("output/undistort_compare.png", compare);
    std::cout << "[Saved] 去畸变对比图已保存至 output/undistort_compare.png\n";

    // 自动验收检查（对照合成棋盘格真值：fx≈620, fy≈622, k1≈-0.38, RMS<0.5 px）
    double fx = K.at<double>(0, 0);
    double fy = K.at<double>(1, 1);
    double k1 = D.at<double>(0, 0);
    double diff_mean = cv::mean(cv::abs(sample_distorted - undistorted))[0];

    bool ok_imgs = (image_points.size() == static_cast<size_t>(num_images));
    bool ok_rms = (rms < 0.5);
    bool ok_k = (std::abs(fx - 620.0) < 15.0 && std::abs(fy - 622.0) < 15.0);
    bool ok_d = (std::abs(k1 - (-0.38)) < 0.05);
    bool ok_map = (diff_mean > 5.0);

    std::cout << "\n========== Part 1 自动验收 ==========\n"
              << "  [" << (ok_imgs ? "PASS" : "FAIL") << "] 10 张棋盘格角点全部检测成功\n"
              << "  [" << (ok_rms ? "PASS" : "FAIL") << "] RMS 重投影误差 < 0.5 px (" << rms << ")\n"
              << "  [" << (ok_k ? "PASS" : "FAIL") << "] 焦距 fx/fy 误差在合理范围内 (" << fx << ", " << fy << ")\n"
              << "  [" << (ok_d ? "PASS" : "FAIL") << "] 桶形畸变系数 k1 符号与量级正确 (" << k1 << ")\n"
              << "  [" << (ok_map ? "PASS" : "FAIL") << "] 图像去畸变已生效 (像素均值变化=" << diff_mean << ")\n";

    if (show_gui)
    {
        cv::imshow("Aim HW1 Part 1 - Distorted vs Undistorted (press any key)", compare);
        cv::waitKey(0);
    }
    return (ok_imgs && ok_rms && ok_k && ok_d && ok_map) ? 0 : 1;
}
