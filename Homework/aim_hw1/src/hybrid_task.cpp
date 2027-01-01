// ============================================================================
// Aim T1 课后作业 Part 2：实时去畸变 + YOLO-Pose 粗定位 + 传统灯条角点精修
//
// 背景（对应 Aim T1 课堂 S13 进阶思路）：
//   YOLO-Pose 抗光照与大 Roll 倾角能力强，但在大 Yaw/Pitch 偏角下角点常有几像素漂移；
//   传统视觉全图跑容易受杂光干扰，但在 YOLO 给出的局部 ROI 内却能精准咬住灯条端点。
//   本作业将两者结合，实现 RM 实战经典管线：
//     - Task 01：从 config/camera.yaml 读取内参 K/D，预计算去畸变映射表并对每帧 remap
//     - Task 02：调用 YoloDetector::detect() 拿粗检测结果，裁剪防越界的局部 ROI
//     - Task 03：在 ROI 内用自适应阈值 + findContours + minAreaRect 精修 4 角点
//                （按 0 TL -> 1 TR -> 2 BR -> 3 BL 排序；精修失败自动回退 YOLO 原始点）
//     - Task 04：同屏绘制 YOLO 原始黄框 vs 精修绿框，并在右上角贴 4x 局部放大镜视窗
//
// 编译与运行（在 Homework/aim_hw1/ 目录下）：
//   cmake -B build && cmake --build build -j
//   ./build/hybrid_task                    # 弹窗实时查看
//   ./build/hybrid_task --no-gui           # 无界面跑完前 300 帧并打印自动验收统计
//   ./build/hybrid_task --save output/demo.mp4 --no-gui --max-frames 300
// ============================================================================

#include <algorithm>
#include <array>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <limits>
#include <string>
#include <vector>

#include <opencv2/opencv.hpp>

#include "yolo_detector.hpp"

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

// 辅助函数：从旋转矩形提取两条短边中点作为灯条上下端点（top.y < bottom.y）
static LocalLightbar extractLightbarFromRect(const cv::RotatedRect& rr, const cv::Point2f& offset)
{
    cv::Point2f v[4];
    rr.points(v);
    float d01 = static_cast<float>(cv::norm(v[0] - v[1]));
    float d12 = static_cast<float>(cv::norm(v[1] - v[2]));

    cv::Point2f p_a, p_b;
    float length = 0.0f, width = 0.0f;
    if (d01 < d12) {
        p_a = 0.5f * (v[0] + v[1]);
        p_b = 0.5f * (v[2] + v[3]);
        width = d01;
        length = d12;
    } else {
        p_a = 0.5f * (v[1] + v[2]);
        p_b = 0.5f * (v[3] + v[0]);
        width = d12;
        length = d01;
    }
    if (p_a.y > p_b.y) std::swap(p_a, p_b);

    LocalLightbar lb;
    lb.top = p_a + offset;
    lb.bottom = p_b + offset;
    lb.center = 0.5f * (lb.top + lb.bottom);
    lb.length = length;
    lb.width = width;
    return lb;
}

// ----------------------------------------------------------------------------
// TODO(student) Task 02：根据 YOLO 4 个角点计算带外扩边距的安全 ROI 矩形
//
// 提示：
//   1) 用 cv::boundingRect(std::vector<cv::Point2f>(det.points.begin(), det.points.end()))
//      拿到紧贴 4 角点的矩形 box；
//   2) 向左右各外扩 pad_x = std::max(12, int(0.35 * box.width))，
//      向上下各外扩 pad_y = std::max(12, int(0.45 * box.height))；
//   3) 与全图边界 cv::Rect(0, 0, frame_size.width, frame_size.height) 取交集 `&`，
//      防止装甲板贴边时数组越界崩溃！
// ----------------------------------------------------------------------------
static cv::Rect computeSafeRoi(const ArmorDetection& det, const cv::Size& frame_size)
{
    // (void)det;
    // (void)frame_size;
    // 在此补全安全 ROI 计算并返回...
    cv::Rect box = cv::boundingRect(std::vector<cv::Point2f>(det.points.begin(), det.points.end()));
    int pad_x = std::max(12, int(0.35 * box.width));
    int pad_y = std::max(12, int(0.45 * box.height));

    return cv::Rect(0, 0, frame_size.width, frame_size.height) & cv::Rect(box.x - pad_x, box.y - pad_y, box.width + 2 * pad_x, box.height + 2 * pad_y);
}

// ----------------------------------------------------------------------------
// TODO(student) Task 03：在局部 ROI 内用传统视觉精修左右灯条 4 个端点（失败自动回退）
//
// 提示：
//   1) 若 roi_rect.empty()，直接回退：out.refined = det.points; out.is_refined = false; return;
//   2) 切片并深拷贝局部图：cv::Mat roi = undist_frame(roi_rect).clone();
//   3) 转灰度并做局部自适应阈值（比全图固定 180 鲁棒得多！）：
//        cv::cvtColor(roi, gray, cv::COLOR_BGR2GRAY);
//        double max_val = 0.0; cv::minMaxLoc(gray, nullptr, &max_val);
//        double thresh = std::max(110.0, max_val * 0.68);
//        cv::threshold(gray, bin, thresh, 255, cv::THRESH_BINARY);
//   4) 用 cv::findContours(bin, contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_NONE) 提取轮廓：
//        过滤面积 < 12 的噪点 → cv::minAreaRect → 调用上面的 extractLightbarFromRect(rr, roi_rect.tl())
//        → 过滤细长比 width/length >= 0.75 或 length < 4 的候选；
//   5) 用 YOLO 原始左侧灯条中心 L_mid = 0.5*(p0+p3) 与右侧灯条中心 R_mid = 0.5*(p1+p2)，
//      分别找离 L_mid、R_mid 最近且下标不同的两条候选灯条 best_L、best_R
//      （距离不超过 std::max(14.0f, 0.35f * armor_w)，且 best_L.center.x < best_R.center.x）；
//   6) 若配对成功：
//        out.refined = {best_L.top, best_R.top, best_R.bottom, best_L.bottom};
//        out.is_refined = true;
//        计算 4 点相对 det.points 的平均欧氏偏移 out.mean_shift_px；
//      若失败：回退保留 det.points，out.is_refined = false。
// ----------------------------------------------------------------------------
static RefinedArmor refineArmorInRoi(const cv::Mat& undist_frame, const ArmorDetection& det)
{
    RefinedArmor out;
    out.raw = det;
    out.refined = det.points;
    out.roi_rect = computeSafeRoi(det, undist_frame.size());
    out.is_refined = false;
    out.mean_shift_px = 0.0f;

    // 在此补全 ROI 内传统灯条端点精修与失败兜底逻辑...
    if (out.roi_rect.empty()) {
        return out;
    }

    //转灰度并做局部自适应阈值
    cv::Mat roi = undist_frame(out.roi_rect).clone();
    cv::Mat gray, bin;
    cv::cvtColor(roi, gray, cv::COLOR_BGR2GRAY);
    double max_val = 0.0; cv::minMaxLoc(gray, nullptr, &max_val);
    double thresh = std::max(110.0, max_val * 0.68);
    cv::threshold(gray, bin, thresh, 255, cv::THRESH_BINARY);

    //提取轮廓并过滤噪点
    std::vector<LocalLightbar> lightbars;
    std::vector<std::vector<cv::Point>> contours;
    cv::findContours(bin, contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_NONE);
    lightbars.reserve(contours.size());

    for (const auto& contour : contours) {
        if (cv::contourArea(contour) < 12) continue;
        cv::RotatedRect rr = cv::minAreaRect(contour);
        LocalLightbar lb = extractLightbarFromRect(rr, out.roi_rect.tl());
        if (lb.width / lb.length >= 0.75f || lb.length < 4.0f) continue;
        lightbars.push_back(lb);
    }

    if (lightbars.size() < 2) {
        return out;
    }

    cv::Point2f L_mid = 0.5f * (det.points[0] + det.points[3]);
    cv::Point2f R_mid = 0.5f * (det.points[1] + det.points[2]);
    
    float armor_w = static_cast<float>(cv::norm(R_mid - L_mid));
    float max_dist = std::max(14.0f, 0.35f * armor_w);

    int idx_L = -1, idx_R = -1;
    float best_L = max_dist, best_R = max_dist;

    //找左边灯条
    for (int i = 0; i < lightbars.size(); ++i) {
        float dist_L = static_cast<float>(cv::norm(lightbars[i].center - L_mid));
        if (dist_L < best_L) {
            best_L = dist_L;
            idx_L = i;
        }
    }
    if (idx_L < 0) return out;

    //找右边灯条
    for (int i = 0; i < lightbars.size(); ++i) {
        if (i == idx_L) continue;
        float dist_R = static_cast<float>(cv::norm(lightbars[i].center - R_mid));
        if (dist_R < best_R) {
            best_R = dist_R;
            idx_R = i;
        }
    }
    if (idx_R < 0) return out;

    //配对失败返回
    if (lightbars[idx_L].center.x >= lightbars[idx_R].center.x) return out;

    out.refined = {lightbars[idx_L].top, lightbars[idx_R].top, lightbars[idx_R].bottom, lightbars[idx_L].bottom};
    out.is_refined = true;

    float shift_sum = 0.0f;
    for (int i = 0; i < 4; ++i) {
        shift_sum += static_cast<float>(cv::norm(out.refined[i] - det.points[i]));
    }
    out.mean_shift_px = shift_sum / 4.0f;

    //(void)extractLightbarFromRect;
    return out;
}

// ----------------------------------------------------------------------------
// TODO(student) Task 04：绘制 YOLO 原始黄框 vs 精修绿框，并在右上角叠加 4x 放大镜视窗
//
// 提示：
//   1) 对每块装甲板 r：
//        - 用黄色 cv::line(..., {0, 220, 255}, 1) 连出 r.raw.points 四边形；
//        - 若 r.is_refined，用亮绿色 cv::line(..., {60, 255, 100}, 2) 连出 r.refined 四边形，
//          并在 4 个精修角点画小绿圆 + 标号 0/1/2/3；
//   2) 选置信度最高且 roi_rect 非空的目标，截取原图 roi 并放大贴到画面右上角（如 320x240）：
//        - 把 YOLO 4 点（黄）与精修 4 点（绿）按缩放比例也画到放大镜里，
//          一眼看清精修后角点如何贴紧灯条端点！
// ----------------------------------------------------------------------------
static void drawComparisonAndZoom(cv::Mat& canvas, const cv::Mat& clean_undist,
                                  const std::vector<RefinedArmor>& armors)
{
    (void)clean_undist;
    for (const auto& r : armors) {
        for (int i = 0; i < 4; ++i) {
            cv::line(canvas, r.raw.points[i], r.raw.points[(i + 1) % 4], {0, 220, 255}, 1);
        }
    }
    // 在此补全精修绿框绘制与右上角 4x 局部放大镜视窗...

    //画精修绿框和角点标号
    for (const auto& r : armors) {
        for (int i = 0; i < 4; ++i) {
            cv::line(canvas, r.refined[i], r.refined[(i + 1) % 4], {60, 255, 100}, 2);
            cv::circle(canvas, r.refined[i], 3, {60, 255, 100}, -1);
            cv::putText(canvas, std::to_string(i), r.refined[i] + cv::Point2f(3, -3), cv::FONT_HERSHEY_SIMPLEX, 0.5, {60, 255, 100}, 1);
        }
    }

    //画右上角放大镜
    int zoom_w = 320, zoom_h = 240;;
    
    int best_idx = -1;
    float best_conf = -1.0f;
    for (int i = 0; i < armors.size(); ++i) {
        if (armors[i].roi_rect.empty()) continue;
        if (armors[i].raw.confidence > best_conf) {
            best_conf = armors[i].raw.confidence;
            best_idx = i;
        }
    }
    if (best_idx < 0) return;

    const auto& target = armors[best_idx];
    const cv::Rect& roi = target.roi_rect;

    //截取原图roi
    cv::Mat roi_img = clean_undist(roi).clone();
    if (roi_img.empty()) return;

    //计算缩放比例
    float scale = std::min(static_cast<float>(zoom_w) / roi.width, static_cast<float>(zoom_h) / roi.height);
    scale = std::min(scale, 4.0f);

    int disp_w = std::max(1, static_cast<int>(roi.width  * scale));
    int disp_h = std::max(1, static_cast<int>(roi.height * scale));

    cv::Mat zoomed;
    cv::resize(roi_img, zoomed, cv::Size(disp_w, disp_h), 0, 0, cv::INTER_LINEAR);

    cv::Mat zoom_view(zoom_h, zoom_w, canvas.type(), cv::Scalar(20, 20, 20));
    int pad_x_z = (zoom_w - disp_w) / 2;
    int pad_y_z = (zoom_h - disp_h) / 2;
    zoomed.copyTo(zoom_view(cv::Rect(pad_x_z, pad_y_z, disp_w, disp_h)));

    //坐标映射
    auto map_pt = [&](const cv::Point2f& p) -> cv::Point {
        cv::Point2f p_in_roi = p - cv::Point2f(static_cast<float>(roi.x), static_cast<float>(roi.y));
        return cv::Point(static_cast<int>(p_in_roi.x * scale) + pad_x_z,
                         static_cast<int>(p_in_roi.y * scale) + pad_y_z);
    };

    //画框
    for (int i = 0; i < 4; ++i) {
        cv::line(zoom_view, map_pt(target.raw.points[i]), map_pt(target.raw.points[(i + 1) % 4]), cv::Scalar(0, 220, 255), 1);

        if (target.is_refined) {
            cv::line(zoom_view, map_pt(target.refined[i]), map_pt(target.refined[(i + 1) % 4]), cv::Scalar(60, 255, 100), 2);
            cv::circle(zoom_view, map_pt(target.refined[i]), 3, cv::Scalar(60, 255, 100), -1);
        }
    }

    //贴视窗（含越界保护）
    cv::Rect dst(canvas.cols - zoom_w, 0, zoom_w, zoom_h);
    if (dst.x >= 0 && dst.y >= 0 &&
        dst.br().x <= canvas.cols && dst.br().y <= canvas.rows) {
        zoom_view.copyTo(canvas(dst));
        cv::rectangle(canvas, dst, cv::Scalar(255, 255, 255), 2);
    }
}

int main(int argc, char** argv)
{
    std::string video_path  = "../../Lecture/Aim_L1/2_hello_detector/assets/video.avi";
    std::string model_path  = "../../Lecture/Aim_L1/2_hello_detector/assets/yolov5.xml";
    std::string camera_yaml = "config/camera.yaml";
    std::string save_path;
    bool show_gui = true;
    int max_frames = 300;

    for (int i = 1; i < argc; ++i) {
        std::string a = argv[i];
        if (a == "--no-gui") show_gui = false;
        else if (a == "--video" && i + 1 < argc) video_path = argv[++i];
        else if (a == "--save" && i + 1 < argc) save_path = argv[++i];
        else if (a == "--max-frames" && i + 1 < argc) max_frames = std::stoi(argv[++i]);
    }

    // 读取相机内参 K 与畸变系数 D
    cv::FileStorage fs(camera_yaml, cv::FileStorage::READ);
    if (!fs.isOpened()) {
        std::cerr << "[ERROR] 无法打开相机配置文件：" << camera_yaml
                  << "（请在 Homework/aim_hw1/ 目录下运行）\n";
        return -1;
    }
    cv::Mat K, D;
    fs["camera_matrix"] >> K;
    fs["distortion_coefficients"] >> D;
    fs.release();

    cv::VideoCapture cap(video_path);
    if (!cap.isOpened()) {
        std::cerr << "[ERROR] 无法打开测试视频：" << video_path << "\n";
        return -1;
    }
    const cv::Size frame_size(
        static_cast<int>(cap.get(cv::CAP_PROP_FRAME_WIDTH)),
        static_cast<int>(cap.get(cv::CAP_PROP_FRAME_HEIGHT)));
    const double fps = std::max(15.0, cap.get(cv::CAP_PROP_FPS));

    // （Bonus 进阶提速：如需用查表去畸变，可在此处循环外预计算 map1/map2：
    cv::Mat map1, map2;
    cv::initUndistortRectifyMap(K, D, cv::Mat(), K, frame_size, CV_16SC2, map1, map2); 
    bool undistort_ok = false;

    YoloDetector detector(model_path, 0.75f, 0.45f, "CPU");

    cv::VideoWriter writer;
    if (!save_path.empty()) {
        writer.open(save_path, cv::VideoWriter::fourcc('m', 'p', '4', 'v'),
                    fps, frame_size);
    }

    int frame_cnt = 0;
    int total_yolo = 0;
    int total_refined = 0;
    double shift_sum = 0.0;

    cv::Mat raw, undist;
    while (cap.read(raw) && frame_cnt < max_frames) {
        ++frame_cnt;
        // --------------------------------------------------------------------
        // TODO(student) Task 01：对当前帧 raw 做去畸变，结果写入 undist
        //
        // 基础实现（推荐，直接调用 OpenCV 接口 1 行搞定）：
        //   cv::undistort(raw, undist, K, D);
        //
        // Bonus 进阶提速（避免每帧重复算映射表）：
        //   在 while 外预计算 map1/map2，此处改为 cv::remap(raw, undist, map1, map2, cv::INTER_LINEAR);
        // --------------------------------------------------------------------
        undist = raw.clone();
        // 在此调用 cv::undistort(raw, undist, K, D); ...
        // cv::undistort(raw, undist, K, D);
        cv::remap(raw, undist, map1, map2, cv::INTER_LINEAR);

        if (frame_cnt == 1) {
            double diff_mean = cv::mean(cv::abs(raw - undist))[0];
            undistort_ok = (diff_mean > 2.0);
        }

        auto detections = detector.detect(undist);
        std::vector<RefinedArmor> results;
        results.reserve(detections.size());
        for (const auto& det : detections) {
            ++total_yolo;
            RefinedArmor r = refineArmorInRoi(undist, det);
            if (r.is_refined) {
                ++total_refined;
                shift_sum += r.mean_shift_px;
            }
            results.push_back(r);
        }

        cv::Mat vis = undist.clone();
        drawComparisonAndZoom(vis, undist, results);

        if (writer.isOpened()) writer.write(vis);
        if (show_gui) {
            cv::imshow("Aim HW1 Part 2 - YOLO (Yellow) vs ROI Refined (Green)", vis);
            int key = cv::waitKey(1);
            if (key == 27 || key == 'q') break;
        }
    }

    double refine_rate = (total_yolo > 0) ? (100.0 * total_refined / total_yolo) : 0.0;
    double mean_shift  = (total_refined > 0) ? (shift_sum / total_refined) : 0.0;

    std::cout << std::fixed << std::setprecision(2);
    std::cout << "\n========== Part 2 自动验收（前 " << frame_cnt << " 帧） ==========\n"
              << "  [" << (undistort_ok ? "PASS" : "FAIL") << "] 图像去畸变已生效 (cv::undistort 或 Bonus remap)\n"
              << "  [" << (total_yolo > 100 ? "PASS" : "FAIL") << "] YOLO 累计检出装甲板：" << total_yolo << " 次\n"
              << "  [" << (refine_rate >= 70.0 ? "PASS" : "FAIL") << "] 传统 ROI 精修成功率："
              << refine_rate << "% (" << total_refined << "/" << total_yolo << ", 要求 >= 70%)\n"
              << "  [" << (mean_shift > 0.3 && mean_shift < 12.0 ? "PASS" : "FAIL")
              << "] 平均角点精修偏移：" << mean_shift << " px (合理区间 0.3 ~ 12.0 px)\n";

    return (undistort_ok && total_yolo > 100 && refine_rate >= 70.0 &&
            mean_shift > 0.3 && mean_shift < 12.0) ? 0 : 1;
}
