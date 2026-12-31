#pragma once
// 13 维整车建模 EKF 实时 OpenCV 可视化面板（教学专用轻量单头文件）
// 支持命令行参数：
//   --no-gui                跳过 OpenCV 窗口显示（仍可正常输出 CSV）
//   --save-frame <path>     将最终渲染帧保存为 PNG/JPG 图像

#include "simple_ekf.hpp"

#include <Eigen/Dense>
#include <opencv2/core.hpp>
#include <opencv2/highgui.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <string>
#include <vector>

namespace rm_tuto {

class RobotVisualizer {
public:
    using StateVector = Eigen::Matrix<double, 13, 1>;
    using MeasurementVector = Eigen::Matrix<double, 4, 1>;

    RobotVisualizer(int argc, char **argv,
                    std::string window_name,
                    int total_steps,
                    double dt,
                    double true_vyaw,
                    double true_r1,
                    double true_r2)
        : window_name_(std::move(window_name)),
          total_steps_(std::max(1, total_steps)),
          total_time_(std::max(1e-3, (total_steps > 1 ? (total_steps - 1) : 1) * dt)),
          true_vyaw_(true_vyaw),
          true_r1_(true_r1),
          true_r2_(true_r2) {
        for (int i = 1; i < argc; ++i) {
            std::string arg = argv[i];
            if (arg == "--no-gui") {
                enable_gui_ = false;
            } else if (arg == "--save-frame" && i + 1 < argc) {
                save_frame_path_ = argv[++i];
            }
        }

        if (enable_gui_) {
            const char *display = std::getenv("DISPLAY");
            const char *wayland = std::getenv("WAYLAND_DISPLAY");
            if ((display == nullptr || display[0] == '\0') &&
                (wayland == nullptr || wayland[0] == '\0')) {
                enable_gui_ = false;
                std::cout << "[RobotVisualizer] No display detected; switching to headless mode (--no-gui).\n";
            }
        }

        gt_path_.reserve(static_cast<size_t>(total_steps_));
        est_path_.reserve(static_cast<size_t>(total_steps_));
        t_hist_.reserve(static_cast<size_t>(total_steps_));
        vyaw_hist_.reserve(static_cast<size_t>(total_steps_));
        r1_hist_.reserve(static_cast<size_t>(total_steps_));
        r2_hist_.reserve(static_cast<size_t>(total_steps_));
    }

    enum class Action {
        Continue,
        Restart,
        Quit,
    };

    ~RobotVisualizer() {
        if (!save_frame_path_.empty() && !frame_saved_ && !canvas_.empty()) {
            cv::imwrite(save_frame_path_, canvas_);
            frame_saved_ = true;
        }
        if (window_created_) {
            try {
                cv::destroyWindow(window_name_);
            } catch (const cv::Exception &) {
            }
        }
    }

    bool isGuiEnabled() const { return enable_gui_; }

    // 新一轮循环开始前清空轨迹与收敛曲线历史，但保留已创建的窗口避免闪烁
    void resetHistory() {
        gt_path_.clear();
        est_path_.clear();
        t_hist_.clear();
        vyaw_hist_.clear();
        r1_hist_.clear();
        r2_hist_.clear();
        paused_ = false;
        has_frame_tp_ = false;
        has_last_frame_ = false;
    }

    // 渲染单帧并处理按键与控速：返回 Continue / Restart / Quit
    Action render(int step,
                  double time,
                  double true_cx,
                  double true_cy,
                  double true_yaw,
                  const StateVector &state,
                  const MeasurementVector &obs,
                  bool has_obs,
                  int matched_id) {
        const bool need_output = enable_gui_ || !save_frame_path_.empty();
        if (!need_output) return Action::Continue;

        // 记录轨迹与曲线历史
        gt_path_.emplace_back(true_cx, true_cy);
        if (std::isfinite(state(0)) && std::isfinite(state(1))) {
            est_path_.emplace_back(state(0), state(1));
        }
        t_hist_.push_back(time);
        vyaw_hist_.push_back(std::isfinite(state(7)) ? state(7) : 0.0);
        r1_hist_.push_back(std::isfinite(state(8)) ? state(8) : 0.0);
        r2_hist_.push_back(std::isfinite(state(9)) ? state(9) : 0.0);

        // 缓存最近一帧数据，供暂停重绘与末帧停留使用
        last_step_ = step;
        last_time_ = time;
        last_true_cx_ = true_cx;
        last_true_cy_ = true_cy;
        last_true_yaw_ = true_yaw;
        last_state_ = state;
        last_obs_ = obs;
        last_has_obs_ = has_obs;
        last_matched_id_ = matched_id;
        has_last_frame_ = true;

        const bool is_last_step = (step >= total_steps_ - 1);

        // 无 GUI 时仅在最后一帧渲染并导出截图，节省运行开销
        if (!enable_gui_) {
            if (is_last_step && !save_frame_path_.empty() && !frame_saved_) {
                drawFrame(step, time, true_cx, true_cy, true_yaw, state, obs, has_obs, matched_id, "DONE");
                if (cv::imwrite(save_frame_path_, canvas_)) {
                    frame_saved_ = true;
                    std::cout << "[RobotVisualizer] Saved frame -> " << save_frame_path_ << "\n";
                } else {
                    std::cerr << "[RobotVisualizer] Failed to save frame -> " << save_frame_path_ << "\n";
                }
            }
            return Action::Continue;
        }

        if (!window_created_) {
            cv::namedWindow(window_name_, cv::WINDOW_AUTOSIZE);
            window_created_ = true;
        }

        const std::string status = is_last_step ? "DONE" : (paused_ ? "PAUSED" : "LIVE");
        drawFrame(step, time, true_cx, true_cy, true_yaw, state, obs, has_obs, matched_id, status);
        cv::imshow(window_name_, canvas_);

        if (is_last_step && !save_frame_path_.empty() && !frame_saved_) {
            if (cv::imwrite(save_frame_path_, canvas_)) {
                frame_saved_ = true;
                std::cout << "[RobotVisualizer] Saved frame -> " << save_frame_path_ << "\n";
            }
        }

        // 精准控速：每步目标 ~15ms（500 步约 7.5s 丝滑循环播放）
        const auto now = std::chrono::steady_clock::now();
        int wait_ms = kTargetStepMs;
        if (has_frame_tp_) {
            const auto elapsed =
                std::chrono::duration_cast<std::chrono::milliseconds>(now - last_frame_tp_).count();
            wait_ms = std::clamp(kTargetStepMs - static_cast<int>(elapsed), 1, kTargetStepMs);
        }
        const int key = pollKey(wait_ms);
        last_frame_tp_ = std::chrono::steady_clock::now();
        has_frame_tp_ = true;

        if (isWindowClosed()) {
            return Action::Quit;
        }
        if (key == 'q' || key == 'Q' || key == 27) {
            return Action::Quit;
        }
        if (key == 'r' || key == 'R') {
            has_frame_tp_ = false;
            return Action::Restart;
        }
        if (key == ' ') {
            Action pause_act = runPauseLoop(status);
            has_frame_tp_ = false;
            return pause_act;
        }
        return Action::Continue;
    }

    // 一轮仿真结束后在末帧停留展示收敛结果（默认 1.0s），随后自动开始下一轮循环
    Action holdEndOfLoop(int hold_ms = 1000) {
        if (!enable_gui_ || !has_last_frame_) return Action::Continue;

        redrawLastFrame("DONE");
        cv::imshow(window_name_, canvas_);

        const auto start_tp = std::chrono::steady_clock::now();
        while (true) {
            const auto elapsed =
                std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::steady_clock::now() - start_tp)
                    .count();
            if (elapsed >= hold_ms) {
                has_frame_tp_ = false;
                return Action::Continue;
            }
            const int slice_ms = std::clamp(hold_ms - static_cast<int>(elapsed), 1, 20);
            const int key = pollKey(slice_ms);
            if (isWindowClosed()) {
                return Action::Quit;
            }
            if (key == 'q' || key == 'Q' || key == 27) {
                return Action::Quit;
            }
            if (key == 'r' || key == 'R') {
                has_frame_tp_ = false;
                return Action::Restart;
            }
            if (key == ' ') {
                Action pause_act = runPauseLoop("DONE");
                has_frame_tp_ = false;
                // 末帧暂停恢复后直接进入下一轮，或按 r/q 响应
                return pause_act;
            }
        }
    }

private:
    static constexpr int kWidth = 1160;
    static constexpr int kHeight = 620;
    static constexpr int kSplitX = 640;
    static constexpr int kTargetStepMs = 15;

    static int pollKey(int delay_ms) {
        const int raw = cv::waitKey(std::max(1, delay_ms));
        return (raw >= 0) ? (raw & 0xFF) : -1;
    }

    // 兼容 GTK3/Wayland/X11/Qt 的窗口关闭检测：
    // 1) Wayland + GTK3 下 WND_PROP_VISIBLE 可能恒返回 -1，仅在曾观测到 >= 1.0 后再 < 1.0 才视为关闭；
    // 2) 窗口存在时 WND_PROP_AUTOSIZE >= 0.0，用户点击关闭按钮销毁窗口后变为 -1.0。
    bool isWindowClosed() {
        if (!window_created_) return false;
        try {
            const double visible = cv::getWindowProperty(window_name_, cv::WND_PROP_VISIBLE);
            if (visible >= 1.0) {
                window_seen_visible_ = true;
            } else if (window_seen_visible_ && visible < 1.0) {
                return true;
            }

            const double autosize = cv::getWindowProperty(window_name_, cv::WND_PROP_AUTOSIZE);
            if (autosize >= 0.0) {
                window_seen_valid_ = true;
            } else if (window_seen_valid_ && autosize < 0.0) {
                return true;
            }
        } catch (const cv::Exception &) {
            return true;
        }
        return false;
    }

    void redrawLastFrame(const std::string &status) {
        if (!has_last_frame_) return;
        drawFrame(last_step_, last_time_, last_true_cx_, last_true_cy_, last_true_yaw_,
                  last_state_, last_obs_, last_has_obs_, last_matched_id_, status);
    }

    Action runPauseLoop(const std::string &resume_status) {
        paused_ = true;
        redrawLastFrame("PAUSED");
        cv::imshow(window_name_, canvas_);
        while (paused_) {
            const int pkey = pollKey(30);
            if (isWindowClosed()) {
                paused_ = false;
                return Action::Quit;
            }
            if (pkey == ' ') {
                paused_ = false;
                redrawLastFrame(resume_status);
                cv::imshow(window_name_, canvas_);
                return Action::Continue;
            }
            if (pkey == 'r' || pkey == 'R') {
                paused_ = false;
                return Action::Restart;
            }
            if (pkey == 'q' || pkey == 'Q' || pkey == 27) {
                paused_ = false;
                return Action::Quit;
            }
        }
        return Action::Continue;
    }

    // 现代清爽深灰暗底配色（BGR）
    static cv::Scalar cBg() { return cv::Scalar(26, 22, 18); }
    static cv::Scalar cCard() { return cv::Scalar(36, 31, 26); }
    static cv::Scalar cPlotBg() { return cv::Scalar(29, 25, 21); }
    static cv::Scalar cBorder() { return cv::Scalar(66, 58, 50); }
    static cv::Scalar cGrid() { return cv::Scalar(46, 41, 35); }
    static cv::Scalar cGridMinor() { return cv::Scalar(36, 32, 27); }
    static cv::Scalar cText() { return cv::Scalar(242, 238, 234); }
    static cv::Scalar cMuted() { return cv::Scalar(162, 155, 146); }
    static cv::Scalar cGt() { return cv::Scalar(160, 156, 150); }
    static cv::Scalar cObsRed() { return cv::Scalar(72, 72, 255); }
    static cv::Scalar cObsGlow() { return cv::Scalar(42, 42, 155); }
    static cv::Scalar cEkfCyan() { return cv::Scalar(255, 232, 56); }
    static cv::Scalar cEkfGlow() { return cv::Scalar(135, 118, 26); }
    static cv::Scalar cGreen() { return cv::Scalar(130, 232, 70); }
    static cv::Scalar cOrange() { return cv::Scalar(75, 138, 255); }
    static cv::Scalar cBlue() { return cv::Scalar(255, 202, 70); }
    static cv::Scalar cAmber() { return cv::Scalar(64, 198, 255); }

    static std::string fmt(double val, int precision = 2, bool show_sign = false) {
        if (!std::isfinite(val)) return "NaN";
        std::ostringstream oss;
        oss << std::fixed << std::setprecision(precision);
        if (show_sign && val >= 0.0) oss << "+";
        oss << val;
        return oss.str();
    }

    static void drawCard(cv::Mat &img, const cv::Rect &r, const cv::Scalar &fill, const cv::Scalar &border) {
        cv::rectangle(img, r, fill, cv::FILLED, cv::LINE_AA);
        cv::rectangle(img, r, border, 1, cv::LINE_AA);
    }

    static void drawDashedLine(cv::Mat &img, cv::Point p1, cv::Point p2,
                               const cv::Scalar &color, int thickness,
                               double dash_len = 7.0, double gap_len = 5.0) {
        double dx = static_cast<double>(p2.x - p1.x);
        double dy = static_cast<double>(p2.y - p1.y);
        double dist = std::hypot(dx, dy);
        if (dist < 1e-3) return;
        double ux = dx / dist;
        double uy = dy / dist;
        double step = dash_len + gap_len;
        for (double s = 0.0; s < dist; s += step) {
            double e = std::min(dist, s + dash_len);
            cv::Point a(static_cast<int>(std::lround(p1.x + ux * s)),
                        static_cast<int>(std::lround(p1.y + uy * s)));
            cv::Point b(static_cast<int>(std::lround(p1.x + ux * e)),
                        static_cast<int>(std::lround(p1.y + uy * e)));
            cv::line(img, a, b, color, thickness, cv::LINE_AA);
        }
    }

    static void drawDashedPolyline(cv::Mat &img, const std::vector<cv::Point> &pts,
                                   const cv::Scalar &color, int thickness,
                                   double dash_len = 7.0, double gap_len = 5.0) {
        if (pts.size() < 2) return;
        double acc = 0.0;
        const double period = dash_len + gap_len;
        for (size_t i = 1; i < pts.size(); ++i) {
            cv::Point p1 = pts[i - 1];
            cv::Point p2 = pts[i];
            double seg = std::hypot(static_cast<double>(p2.x - p1.x), static_cast<double>(p2.y - p1.y));
            if (seg < 0.5) continue;
            if (std::fmod(acc, period) < dash_len) {
                cv::line(img, p1, p2, color, thickness, cv::LINE_AA);
            }
            acc += seg;
        }
    }

    static void drawCenteredText(cv::Mat &img, const std::string &text, cv::Point center,
                                 double scale, const cv::Scalar &color, int thickness = 1) {
        int baseline = 0;
        cv::Size sz = cv::getTextSize(text, cv::FONT_HERSHEY_SIMPLEX, scale, thickness, &baseline);
        cv::Point org(center.x - sz.width / 2, center.y + sz.height / 2);
        cv::putText(img, text, org, cv::FONT_HERSHEY_SIMPLEX, scale, color, thickness, cv::LINE_AA);
    }

    static void drawRightText(cv::Mat &img, const std::string &text, cv::Point right_baseline,
                              double scale, const cv::Scalar &color, int thickness = 1) {
        int baseline = 0;
        cv::Size sz = cv::getTextSize(text, cv::FONT_HERSHEY_SIMPLEX, scale, thickness, &baseline);
        cv::Point org(right_baseline.x - sz.width, right_baseline.y);
        cv::putText(img, text, org, cv::FONT_HERSHEY_SIMPLEX, scale, color, thickness, cv::LINE_AA);
    }

    void drawFrame(int step,
                   double time,
                   double true_cx,
                   double true_cy,
                   double true_yaw,
                   const StateVector &state,
                   const MeasurementVector &obs,
                   bool has_obs,
                   int matched_id,
                   const std::string &status_text) {
        canvas_.create(kHeight, kWidth, CV_8UC3);
        canvas_.setTo(cBg());

        // 左右分栏分割线
        cv::line(canvas_, cv::Point(kSplitX, 12), cv::Point(kSplitX, kHeight - 12), cBorder(), 1, cv::LINE_AA);

        drawLeftTopDown(true_cx, true_cy, true_yaw, state, obs, has_obs, matched_id, status_text);
        drawRightHud(step, time, true_cx, true_cy, state, matched_id);
        drawVyawPlot();
        drawRadiusPlot();
    }

    void drawLeftTopDown(double true_cx,
                         double true_cy,
                         double true_yaw,
                         const StateVector &state,
                         const MeasurementVector &obs,
                         bool has_obs,
                         int matched_id,
                         const std::string &status_text) {
        // 顶部标题与状态徽章（标题与左侧画布左边缘对齐，避免与 Y (m) 轴标签贴近）
        cv::putText(canvas_, "Top-Down XY Tracking (gimbal_odom)", cv::Point(54, 30),
                    cv::FONT_HERSHEY_SIMPLEX, 0.60, cText(), 1, cv::LINE_AA);

        cv::Rect badge(528, 11, 96, 24);
        cv::Scalar badge_col = (status_text == "PAUSED") ? cAmber()
                             : (status_text == "LIVE")   ? cGreen()
                                                         : cEkfCyan();
        cv::rectangle(canvas_, badge, cv::Scalar(34, 40, 38), cv::FILLED, cv::LINE_AA);
        cv::rectangle(canvas_, badge, badge_col, 1, cv::LINE_AA);
        drawCenteredText(canvas_, status_text, cv::Point(badge.x + badge.width / 2, badge.y + badge.height / 2),
                         0.44, badge_col, 1);

        // 俯视主画布区域（等比例米制坐标）
        const cv::Rect plot(54, 48, 570, 518);
        drawCard(canvas_, plot, cPlotBg(), cBorder());

        const double scale = 98.0;  // px / m
        const double x_min = -0.35;
        const double y_min = -2.25;
        const double x_max = x_min + plot.width / scale;
        const double y_max = y_min + plot.height / scale;

        auto worldToPx = [&](double wx, double wy) -> cv::Point {
            double cx_w = std::clamp(wx, x_min - 5.0, x_max + 5.0);
            double cy_w = std::clamp(wy, y_min - 5.0, y_max + 5.0);
            int px = static_cast<int>(std::lround(plot.x + (cx_w - x_min) * scale));
            int py = static_cast<int>(std::lround(plot.y + plot.height - (cy_w - y_min) * scale));
            return cv::Point(px, py);
        };

        // 网格线与刻度（0.5m 细网格 + 1.0m 主网格）
        for (int xi = 0; xi <= 12; ++xi) {
            double gx = xi * 0.5;
            if (gx < x_min || gx > x_max) continue;
            int px = worldToPx(gx, 0.0).x;
            bool major = (xi % 2 == 0);
            cv::line(canvas_, cv::Point(px, plot.y + 1), cv::Point(px, plot.y + plot.height - 1),
                     major ? cGrid() : cGridMinor(), 1, cv::LINE_AA);
            if (major) {
                drawCenteredText(canvas_, fmt(gx, 0), cv::Point(px, plot.y + plot.height + 15),
                                 0.42, cMuted(), 1);
            }
        }
        for (int yi = -4; yi <= 6; ++yi) {
            double gy = yi * 0.5;
            if (gy < y_min || gy > y_max) continue;
            int py = worldToPx(0.0, gy).y;
            bool major = (yi % 2 == 0);
            cv::line(canvas_, cv::Point(plot.x + 1, py), cv::Point(plot.x + plot.width - 1, py),
                     major ? cGrid() : cGridMinor(), 1, cv::LINE_AA);
            if (major) {
                drawRightText(canvas_, fmt(gy, 0), cv::Point(plot.x - 8, py + 4),
                              0.42, cMuted(), 1);
            }
        }

        // 裁剪子画布：保证所有轨迹、车体轮廓与观测不越界
        cv::Mat plot_roi = canvas_(plot);
        auto worldToRoi = [&](double wx, double wy) -> cv::Point {
            cv::Point p = worldToPx(wx, wy);
            return cv::Point(p.x - plot.x, p.y - plot.y);
        };

        // 我方相机 / 原点标注 (0, 0)
        cv::Point cam_pt = worldToRoi(0.0, 0.0);
        cv::line(plot_roi, cam_pt, worldToRoi(1.1, 0.45), cv::Scalar(52, 58, 48), 1, cv::LINE_AA);
        cv::line(plot_roi, cam_pt, worldToRoi(1.1, -0.45), cv::Scalar(52, 58, 48), 1, cv::LINE_AA);
        std::vector<cv::Point> cam_tri = {
            cv::Point(cam_pt.x + 9, cam_pt.y),
            cv::Point(cam_pt.x - 6, cam_pt.y - 6),
            cv::Point(cam_pt.x - 6, cam_pt.y + 6)
        };
        cv::fillConvexPoly(plot_roi, cam_tri, cAmber(), cv::LINE_AA);
        cv::circle(plot_roi, cam_pt, 2, cBg(), cv::FILLED, cv::LINE_AA);
        cv::putText(plot_roi, "Camera (0,0)", cv::Point(cam_pt.x - 24, cam_pt.y - 26),
                    cv::FONT_HERSHEY_SIMPLEX, 0.42, cAmber(), 1, cv::LINE_AA);

        // EKF 估计中心轨迹（青色平滑细线）
        if (est_path_.size() >= 2) {
            std::vector<cv::Point> est_pts;
            est_pts.reserve(est_path_.size());
            for (const auto &p : est_path_) est_pts.push_back(worldToRoi(p.x, p.y));
            cv::polylines(plot_roi, est_pts, false, cEkfCyan(), 2, cv::LINE_AA);
        }

        // 真值中心轨迹（浅灰虚线叠加在上层，便于直观对比 EKF 贴合精度）
        if (gt_path_.size() >= 2) {
            std::vector<cv::Point> gt_pts;
            gt_pts.reserve(gt_path_.size());
            for (const auto &p : gt_path_) gt_pts.push_back(worldToRoi(p.x, p.y));
            drawDashedPolyline(plot_roi, gt_pts, cv::Scalar(185, 182, 178), 1, 7.0, 5.0);
        }

        // 辅助函数：绘制装甲板线段（垂直于 armor_yaw 方向）
        const double armor_half_w = 0.085;  // 0.17m 可视化长度，清晰易辨认
        auto armorEndpointsRoi = [&](double ax, double ay, double yaw) {
            double tx = -std::sin(yaw) * armor_half_w;
            double ty = std::cos(yaw) * armor_half_w;
            return std::make_pair(worldToRoi(ax - tx, ay - ty), worldToRoi(ax + tx, ay + ty));
        };

        // 1) 淡灰虚线真值车体轮廓（4 块真值装甲板 + 轮廓框 + 真值中心）
        std::vector<cv::Point> gt_armor_centers(4);
        for (int id = 0; id < 4; ++id) {
            double r_id = (id % 2 == 0) ? true_r1_ : true_r2_;
            double a_yaw = normalizeAngle(true_yaw + id * M_PI / 2.0);
            double ax = true_cx - r_id * std::cos(a_yaw);
            double ay = true_cy - r_id * std::sin(a_yaw);
            gt_armor_centers[id] = worldToRoi(ax, ay);
            auto [p1, p2] = armorEndpointsRoi(ax, ay, a_yaw);
            drawDashedLine(plot_roi, p1, p2, cGt(), 2, 4.0, 3.0);
        }
        for (int id = 0; id < 4; ++id) {
            drawDashedLine(plot_roi, gt_armor_centers[id], gt_armor_centers[(id + 1) % 4],
                           cv::Scalar(105, 102, 98), 1, 4.0, 4.0);
        }
        cv::Point gt_c = worldToRoi(true_cx, true_cy);
        cv::line(plot_roi, cv::Point(gt_c.x - 5, gt_c.y), cv::Point(gt_c.x + 5, gt_c.y), cGt(), 1, cv::LINE_AA);
        cv::line(plot_roi, cv::Point(gt_c.x, gt_c.y - 5), cv::Point(gt_c.x, gt_c.y + 5), cGt(), 1, cv::LINE_AA);

        // 2) 青色发光 4 块 EKF 重建装甲板（带编号 0~3）+ 估计车体中心
        const bool state_ok = std::isfinite(state(0)) && std::isfinite(state(1)) &&
                              std::isfinite(state(6)) && std::isfinite(state(8)) && std::isfinite(state(9));
        if (state_ok) {
            const double est_cx = state(0);
            const double est_cy = state(1);
            const double est_yaw = state(6);
            const double est_r1 = std::clamp(state(8), 0.05, 1.0);
            const double est_r2 = std::clamp(state(9), 0.05, 1.0);

            cv::Point est_c = worldToRoi(est_cx, est_cy);
            std::vector<cv::Point> est_armor_centers(4);
            for (int id = 0; id < 4; ++id) {
                double r_id = (id % 2 == 0) ? est_r1 : est_r2;
                double a_yaw = normalizeAngle(est_yaw + id * M_PI / 2.0);
                double ax = est_cx - r_id * std::cos(a_yaw);
                double ay = est_cy - r_id * std::sin(a_yaw);
                est_armor_centers[id] = worldToRoi(ax, ay);
            }

            // 车体中心到各装甲板的细骨架连线，直观呈现 r1/r2 几何结构
            for (int id = 0; id < 4; ++id) {
                cv::line(plot_roi, est_c, est_armor_centers[id], cv::Scalar(92, 85, 30), 1, cv::LINE_AA);
                cv::line(plot_roi, est_armor_centers[id], est_armor_centers[(id + 1) % 4],
                         cv::Scalar(115, 102, 30), 1, cv::LINE_AA);
            }

            // 4 块发光装甲板 + ID 编号
            for (int id = 0; id < 4; ++id) {
                double r_id = (id % 2 == 0) ? est_r1 : est_r2;
                double a_yaw = normalizeAngle(est_yaw + id * M_PI / 2.0);
                double ax = est_cx - r_id * std::cos(a_yaw);
                double ay = est_cy - r_id * std::sin(a_yaw);
                auto [p1, p2] = armorEndpointsRoi(ax, ay, a_yaw);

                const bool is_matched = (id == matched_id);
                cv::line(plot_roi, p1, p2, is_matched ? cv::Scalar(180, 165, 45) : cEkfGlow(),
                         is_matched ? 8 : 6, cv::LINE_AA);
                cv::line(plot_roi, p1, p2, is_matched ? cv::Scalar(255, 250, 140) : cEkfCyan(),
                         is_matched ? 3 : 2, cv::LINE_AA);

                // 外侧编号 0~3
                double lx = ax - 0.14 * std::cos(a_yaw);
                double ly = ay - 0.14 * std::sin(a_yaw);
                cv::Point lp = worldToRoi(lx, ly);
                drawCenteredText(plot_roi, std::to_string(id), lp, 0.44,
                                 is_matched ? cText() : cEkfCyan(), 1);
            }

            // EKF 车体中心点（青色发光圆点 + 白芯）
            cv::circle(plot_roi, est_c, 7, cEkfGlow(), cv::FILLED, cv::LINE_AA);
            cv::circle(plot_roi, est_c, 4, cEkfCyan(), cv::FILLED, cv::LINE_AA);
            cv::circle(plot_roi, est_c, 2, cText(), cv::FILLED, cv::LINE_AA);
        }

        // 3) 亮红色加粗线段：当前帧收到的含噪单板观测 + 视线虚线
        if (has_obs && std::isfinite(obs(0)) && std::isfinite(obs(1)) && std::isfinite(obs(3))) {
            cv::Point obs_c = worldToRoi(obs(0), obs(1));
            drawDashedLine(plot_roi, cam_pt, obs_c, cv::Scalar(55, 55, 130), 1, 6.0, 6.0);
            auto [op1, op2] = armorEndpointsRoi(obs(0), obs(1), obs(3));
            cv::line(plot_roi, op1, op2, cObsGlow(), 9, cv::LINE_AA);
            cv::line(plot_roi, op1, op2, cObsRed(), 4, cv::LINE_AA);
            cv::circle(plot_roi, obs_c, 3, cv::Scalar(210, 210, 255), cv::FILLED, cv::LINE_AA);
        }

        // 左下角简洁图例卡片（固定在 plot 内左下角，不遮挡相机和车体轨迹）
        cv::Rect leg(12, plot.height - 96, 224, 84);
        drawCard(plot_roi, leg, cv::Scalar(24, 21, 18), cBorder());

        // Row 1: GT dashed
        drawDashedLine(plot_roi, cv::Point(leg.x + 12, leg.y + 20), cv::Point(leg.x + 36, leg.y + 20), cGt(), 2, 4.0, 3.0);
        cv::putText(plot_roi, "GT Robot & Path", cv::Point(leg.x + 44, leg.y + 24),
                    cv::FONT_HERSHEY_SIMPLEX, 0.42, cText(), 1, cv::LINE_AA);

        // Row 2: Red obs
        cv::line(plot_roi, cv::Point(leg.x + 12, leg.y + 44), cv::Point(leg.x + 36, leg.y + 44), cObsGlow(), 7, cv::LINE_AA);
        cv::line(plot_roi, cv::Point(leg.x + 12, leg.y + 44), cv::Point(leg.x + 36, leg.y + 44), cObsRed(), 3, cv::LINE_AA);
        cv::putText(plot_roi, "Noisy Single-Armor Obs", cv::Point(leg.x + 44, leg.y + 48),
                    cv::FONT_HERSHEY_SIMPLEX, 0.42, cText(), 1, cv::LINE_AA);

        // Row 3: EKF cyan
        cv::line(plot_roi, cv::Point(leg.x + 12, leg.y + 68), cv::Point(leg.x + 36, leg.y + 68), cEkfGlow(), 6, cv::LINE_AA);
        cv::line(plot_roi, cv::Point(leg.x + 12, leg.y + 68), cv::Point(leg.x + 36, leg.y + 68), cEkfCyan(), 2, cv::LINE_AA);
        cv::putText(plot_roi, "EKF 4-Armor & Center", cv::Point(leg.x + 44, leg.y + 72),
                    cv::FONT_HERSHEY_SIMPLEX, 0.42, cText(), 1, cv::LINE_AA);

        // 轴标签与底部按键提示
        cv::putText(canvas_, "Y (m)", cv::Point(8, 43),
                    cv::FONT_HERSHEY_SIMPLEX, 0.43, cMuted(), 1, cv::LINE_AA);
        cv::putText(canvas_, "X (m)", cv::Point(plot.x, kHeight - 10),
                    cv::FONT_HERSHEY_SIMPLEX, 0.42, cMuted(), 1, cv::LINE_AA);
        drawRightText(canvas_, "Space: pause | r: restart | q/ESC: quit (Looping)",
                      cv::Point(plot.x + plot.width, kHeight - 10),
                      0.40, cMuted(), 1);
    }

    void drawRightHud(int step,
                      double time,
                      double true_cx,
                      double true_cy,
                      const StateVector &state,
                      int matched_id) {
        const cv::Rect card(654, 14, 492, 142);
        drawCard(canvas_, card, cCard(), cBorder());

        // 顶栏标题 + 进度条
        cv::putText(canvas_, "TELEMETRY HUD", cv::Point(card.x + 14, card.y + 22),
                    cv::FONT_HERSHEY_SIMPLEX, 0.50, cText(), 1, cv::LINE_AA);

        const double progress = std::clamp(static_cast<double>(step + 1) / total_steps_, 0.0, 1.0);
        cv::Rect pbar(card.x + 210, card.y + 13, 200, 8);
        cv::rectangle(canvas_, pbar, cPlotBg(), cv::FILLED, cv::LINE_AA);
        cv::Rect pfill(pbar.x, pbar.y, static_cast<int>(std::lround(pbar.width * progress)), pbar.height);
        if (pfill.width > 0) cv::rectangle(canvas_, pfill, cEkfCyan(), cv::FILLED, cv::LINE_AA);
        cv::rectangle(canvas_, pbar, cBorder(), 1, cv::LINE_AA);

        std::string pct = std::to_string(static_cast<int>(std::lround(progress * 100.0))) + "%";
        drawRightText(canvas_, pct, cv::Point(card.x + card.width - 14, card.y + 21), 0.42, cMuted(), 1);

        double center_err = std::hypot(state(0) - true_cx, state(1) - true_cy);
        cv::Scalar err_col = (!std::isfinite(center_err) || center_err > 0.15) ? cObsRed()
                           : (center_err > 0.05)                               ? cAmber()
                                                                               : cGreen();

        auto drawTile = [&](const cv::Rect &r, const std::string &label,
                            const std::string &value, const cv::Scalar &val_col) {
            drawCard(canvas_, r, cPlotBg(), cBorder());
            cv::putText(canvas_, label, cv::Point(r.x + 10, r.y + 16),
                        cv::FONT_HERSHEY_SIMPLEX, 0.38, cMuted(), 1, cv::LINE_AA);
            cv::putText(canvas_, value, cv::Point(r.x + 10, r.y + 39),
                        cv::FONT_HERSHEY_SIMPLEX, 0.58, val_col, 1, cv::LINE_AA);
        };

        // Row 1: t (s), Center Err (m), matched_id
        drawTile(cv::Rect(card.x + 12, card.y + 34, 150, 46), "t (s)", fmt(time, 2) + " s", cText());
        drawTile(cv::Rect(card.x + 171, card.y + 34, 150, 46), "Center Err (m)", fmt(center_err, 3) + " m", err_col);
        std::string id_str = (matched_id >= 0) ? ("ID #" + std::to_string(matched_id)) : "NONE";
        drawTile(cv::Rect(card.x + 330, card.y + 34, 150, 46), "matched_id", id_str, cEkfCyan());

        // Row 2: vyaw (rad/s), r1 / r2 (m)
        drawTile(cv::Rect(card.x + 12, card.y + 88, 229, 46),
                 "vyaw (GT " + fmt(true_vyaw_, 1) + " rad/s)",
                 fmt(state(7), 2, true) + " rad/s", cGreen());
        drawTile(cv::Rect(card.x + 251, card.y + 88, 229, 46),
                 "r1 / r2 (GT " + fmt(true_r1_, 2) + " / " + fmt(true_r2_, 2) + ")",
                 fmt(state(8), 3) + " / " + fmt(state(9), 3) + " m", cText());
    }

    void drawVyawPlot() {
        const cv::Rect card(654, 168, 492, 214);
        drawCard(canvas_, card, cCard(), cBorder());

        cv::putText(canvas_, "vyaw Convergence (rad/s)", cv::Point(card.x + 14, card.y + 22),
                    cv::FONT_HERSHEY_SIMPLEX, 0.48, cText(), 1, cv::LINE_AA);

        // 右上角紧凑图例
        drawDashedLine(canvas_, cv::Point(card.x + 306, card.y + 18), cv::Point(card.x + 328, card.y + 18),
                       cGt(), 2, 4.0, 3.0);
        cv::putText(canvas_, "GT " + fmt(true_vyaw_, 1), cv::Point(card.x + 334, card.y + 22),
                    cv::FONT_HERSHEY_SIMPLEX, 0.39, cMuted(), 1, cv::LINE_AA);
        cv::line(canvas_, cv::Point(card.x + 412, card.y + 18), cv::Point(card.x + 434, card.y + 18),
                 cGreen(), 2, cv::LINE_AA);
        cv::putText(canvas_, "EKF", cv::Point(card.x + 440, card.y + 22),
                    cv::FONT_HERSHEY_SIMPLEX, 0.39, cGreen(), 1, cv::LINE_AA);

        const cv::Rect plot(card.x + 52, card.y + 40, card.width - 66, 144);
        drawCard(canvas_, plot, cPlotBg(), cBorder());

        const double y_min = -0.8;
        const double y_max = 6.4;
        auto toPx = [&](double t, double v) -> cv::Point {
            double ct = std::clamp(t, 0.0, total_time_);
            double cv_val = std::clamp(v, y_min, y_max);
            int px = static_cast<int>(std::lround(plot.x + (ct / total_time_) * plot.width));
            int py = static_cast<int>(std::lround(plot.y + plot.height - ((cv_val - y_min) / (y_max - y_min)) * plot.height));
            return cv::Point(px, py);
        };

        // Y 轴网格与刻度
        for (double yv : {0.0, 2.0, 4.0, 6.0}) {
            int py = toPx(0.0, yv).y;
            cv::line(canvas_, cv::Point(plot.x + 1, py), cv::Point(plot.x + plot.width - 1, py),
                     cGrid(), 1, cv::LINE_AA);
            drawRightText(canvas_, fmt(yv, 0), cv::Point(plot.x - 7, py + 4), 0.39, cMuted(), 1);
        }
        // X 轴网格与刻度
        int max_sec = static_cast<int>(std::ceil(total_time_));
        for (int s = 0; s <= max_sec; ++s) {
            int px = toPx(static_cast<double>(s), 0.0).x;
            cv::line(canvas_, cv::Point(px, plot.y + 1), cv::Point(px, plot.y + plot.height - 1),
                     cGrid(), 1, cv::LINE_AA);
            drawCenteredText(canvas_, std::to_string(s) + "s", cv::Point(px, plot.y + plot.height + 15),
                             0.39, cMuted(), 1);
        }

        // 真值虚线
        int gt_y = toPx(0.0, true_vyaw_).y;
        drawDashedLine(canvas_, cv::Point(plot.x + 1, gt_y), cv::Point(plot.x + plot.width - 1, gt_y),
                       cGt(), 1, 6.0, 4.0);

        // 实时绿色收敛曲线
        if (t_hist_.size() >= 2) {
            std::vector<cv::Point> pts;
            pts.reserve(t_hist_.size());
            for (size_t i = 0; i < t_hist_.size(); ++i) {
                pts.push_back(toPx(t_hist_[i], vyaw_hist_[i]));
            }
            cv::polylines(canvas_, pts, false, cGreen(), 2, cv::LINE_AA);
            cv::circle(canvas_, pts.back(), 4, cGreen(), cv::FILLED, cv::LINE_AA);
            cv::circle(canvas_, pts.back(), 2, cText(), cv::FILLED, cv::LINE_AA);
        }
    }

    void drawRadiusPlot() {
        const cv::Rect card(654, 394, 492, 212);
        drawCard(canvas_, card, cCard(), cBorder());

        cv::putText(canvas_, "Dual-Radius r1 / r2 (m)", cv::Point(card.x + 14, card.y + 22),
                    cv::FONT_HERSHEY_SIMPLEX, 0.48, cText(), 1, cv::LINE_AA);

        // 右上角紧凑图例
        cv::line(canvas_, cv::Point(card.x + 258, card.y + 18), cv::Point(card.x + 278, card.y + 18),
                 cOrange(), 2, cv::LINE_AA);
        cv::putText(canvas_, "r1 (" + fmt(true_r1_, 2) + ")", cv::Point(card.x + 284, card.y + 22),
                    cv::FONT_HERSHEY_SIMPLEX, 0.39, cOrange(), 1, cv::LINE_AA);
        cv::line(canvas_, cv::Point(card.x + 372, card.y + 18), cv::Point(card.x + 392, card.y + 18),
                 cBlue(), 2, cv::LINE_AA);
        cv::putText(canvas_, "r2 (" + fmt(true_r2_, 2) + ")", cv::Point(card.x + 398, card.y + 22),
                    cv::FONT_HERSHEY_SIMPLEX, 0.39, cBlue(), 1, cv::LINE_AA);

        const cv::Rect plot(card.x + 52, card.y + 40, card.width - 66, 142);
        drawCard(canvas_, plot, cPlotBg(), cBorder());

        const double y_min = 0.15;
        const double y_max = 0.33;
        auto toPx = [&](double t, double v) -> cv::Point {
            double ct = std::clamp(t, 0.0, total_time_);
            double cv_val = std::clamp(v, y_min, y_max);
            int px = static_cast<int>(std::lround(plot.x + (ct / total_time_) * plot.width));
            int py = static_cast<int>(std::lround(plot.y + plot.height - ((cv_val - y_min) / (y_max - y_min)) * plot.height));
            return cv::Point(px, py);
        };

        // Y 轴网格与刻度
        for (double yv : {0.16, 0.20, 0.24, 0.28, 0.32}) {
            int py = toPx(0.0, yv).y;
            cv::line(canvas_, cv::Point(plot.x + 1, py), cv::Point(plot.x + plot.width - 1, py),
                     cGrid(), 1, cv::LINE_AA);
            drawRightText(canvas_, fmt(yv, 2), cv::Point(plot.x - 7, py + 4), 0.39, cMuted(), 1);
        }
        // X 轴网格与刻度
        int max_sec = static_cast<int>(std::ceil(total_time_));
        for (int s = 0; s <= max_sec; ++s) {
            int px = toPx(static_cast<double>(s), y_min).x;
            cv::line(canvas_, cv::Point(px, plot.y + 1), cv::Point(px, plot.y + plot.height - 1),
                     cGrid(), 1, cv::LINE_AA);
            drawCenteredText(canvas_, std::to_string(s) + "s", cv::Point(px, plot.y + plot.height + 15),
                             0.39, cMuted(), 1);
        }

        // 真值虚线（r1 橙虚线，r2 蓝虚线）
        int gt_r1_y = toPx(0.0, true_r1_).y;
        int gt_r2_y = toPx(0.0, true_r2_).y;
        drawDashedLine(canvas_, cv::Point(plot.x + 1, gt_r1_y), cv::Point(plot.x + plot.width - 1, gt_r1_y),
                       cv::Scalar(65, 100, 175), 1, 6.0, 4.0);
        drawDashedLine(canvas_, cv::Point(plot.x + 1, gt_r2_y), cv::Point(plot.x + plot.width - 1, gt_r2_y),
                       cv::Scalar(170, 138, 60), 1, 6.0, 4.0);

        // 实时 r1 / r2 收敛曲线
        if (t_hist_.size() >= 2) {
            std::vector<cv::Point> pts1, pts2;
            pts1.reserve(t_hist_.size());
            pts2.reserve(t_hist_.size());
            for (size_t i = 0; i < t_hist_.size(); ++i) {
                pts1.push_back(toPx(t_hist_[i], r1_hist_[i]));
                pts2.push_back(toPx(t_hist_[i], r2_hist_[i]));
            }
            cv::polylines(canvas_, pts1, false, cOrange(), 2, cv::LINE_AA);
            cv::polylines(canvas_, pts2, false, cBlue(), 2, cv::LINE_AA);
            cv::circle(canvas_, pts1.back(), 4, cOrange(), cv::FILLED, cv::LINE_AA);
            cv::circle(canvas_, pts2.back(), 4, cBlue(), cv::FILLED, cv::LINE_AA);
        }
    }

    std::string window_name_;
    int total_steps_ = 1;
    double total_time_ = 5.0;
    double true_vyaw_ = 4.0;
    double true_r1_ = 0.26;
    double true_r2_ = 0.20;

    bool enable_gui_ = true;
    bool window_created_ = false;
    bool window_seen_visible_ = false;
    bool window_seen_valid_ = false;
    bool paused_ = false;
    bool frame_saved_ = false;
    bool has_frame_tp_ = false;
    std::chrono::steady_clock::time_point last_frame_tp_{};
    std::string save_frame_path_;

    bool has_last_frame_ = false;
    int last_step_ = 0;
    double last_time_ = 0.0;
    double last_true_cx_ = 0.0;
    double last_true_cy_ = 0.0;
    double last_true_yaw_ = 0.0;
    StateVector last_state_ = StateVector::Zero();
    MeasurementVector last_obs_ = MeasurementVector::Zero();
    bool last_has_obs_ = false;
    int last_matched_id_ = -1;

    cv::Mat canvas_;
    std::vector<cv::Point2d> gt_path_;
    std::vector<cv::Point2d> est_path_;
    std::vector<double> t_hist_;
    std::vector<double> vyaw_hist_;
    std::vector<double> r1_hist_;
    std::vector<double> r2_hist_;
};

}  // namespace rm_tuto
