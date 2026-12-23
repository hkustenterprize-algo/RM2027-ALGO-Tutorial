#include "auto_aim_capstone/simulator.hpp"

#include <algorithm>
#include <cmath>
#include <deque>
#include <iomanip>
#include <iostream>
#include <opencv2/calib3d.hpp>
#include <opencv2/imgproc.hpp>
#include <sstream>
#include <stdexcept>

namespace rm_capstone {

namespace {

struct DelayedCommand {
    double apply_time = 0.0;
    AimCommand cmd;
};

// 内部延迟队列（按仿真器实例挂载在文件局部 map 避免污染头文件 ABI）
// 为简单与线程安全，直接通过 helper 封装在 simulator.cpp 内部状态
}  // namespace

SimConfig SimConfig::loadFromYaml(const std::string &yaml_path) {
    SimConfig cfg;
    cv::FileStorage fs(yaml_path, cv::FileStorage::READ);
    if (!fs.isOpened()) {
        throw std::runtime_error("Failed to open config file: " + yaml_path);
    }

    auto readDouble = [&](const char *key, double &dst) {
        if (!fs[key].empty()) dst = static_cast<double>(fs[key]);
    };
    auto readInt = [&](const char *key, int &dst) {
        if (!fs[key].empty()) dst = static_cast<int>(fs[key]);
    };

    readInt("image_width", cfg.image_width);
    readInt("image_height", cfg.image_height);
    if (!fs["camera_matrix"].empty()) fs["camera_matrix"] >> cfg.camera_matrix;
    if (!fs["distortion_coefficients"].empty()) fs["distortion_coefficients"] >> cfg.dist_coeffs;

    readDouble("armor_width_m", cfg.armor_width_m);
    readDouble("armor_height_m", cfg.armor_height_m);
    readDouble("armor_hitbox_width_m", cfg.armor_hitbox_width_m);
    readDouble("armor_hitbox_height_m", cfg.armor_hitbox_height_m);
    readDouble("armor_tilt_deg", cfg.armor_tilt_deg);

    readDouble("gimbal_pivot_z_m", cfg.gimbal_pivot_z_m);
    double cx = cfg.cam_in_gimbal.x(), cy = cfg.cam_in_gimbal.y(), cz = cfg.cam_in_gimbal.z();
    readDouble("cam_offset_x_m", cx);
    readDouble("cam_offset_y_m", cy);
    readDouble("cam_offset_z_m", cz);
    cfg.cam_in_gimbal = Eigen::Vector3d(cx, cy, cz);

    double mx = cfg.muzzle_in_gimbal.x(), my = cfg.muzzle_in_gimbal.y(), mz = cfg.muzzle_in_gimbal.z();
    readDouble("muzzle_offset_x_m", mx);
    readDouble("muzzle_offset_y_m", my);
    readDouble("muzzle_offset_z_m", mz);
    cfg.muzzle_in_gimbal = Eigen::Vector3d(mx, my, mz);

    readDouble("bullet_speed_mps", cfg.bullet_speed_mps);
    readDouble("bullet_speed_noise_std", cfg.bullet_speed_noise_std);
    readDouble("gravity_mps2", cfg.gravity_mps2);
    readDouble("air_drag_k", cfg.air_drag_k);
    readDouble("fire_cooldown_s", cfg.fire_cooldown_s);
    readDouble("system_latency_s", cfg.system_latency_s);

    readDouble("vision_fps", cfg.vision_fps);
    readDouble("physics_hz", cfg.physics_hz);
    readDouble("gimbal_max_yaw_rate_rps", cfg.gimbal_max_yaw_rate_rps);
    readDouble("gimbal_max_pitch_rate_rps", cfg.gimbal_max_pitch_rate_rps);
    readDouble("gimbal_kp", cfg.gimbal_kp);

    if (!fs["enemy_color"].empty()) {
        std::string color_str;
        fs["enemy_color"] >> color_str;
        cfg.enemy_color = (color_str == "BLUE" || color_str == "blue") ? ArmorColor::BLUE : ArmorColor::RED;
    }

    return cfg;
}

// 用一个静态成员表或简单延迟缓冲不够优雅；我们在 simulator.hpp 中不改接口的前提下，
// 使用一个按 this 指针索引的轻量延迟队列（单线程/多实例均安全，析构时自动清理）。
// 更干净的做法：直接用 thread_local map<const ClosedLoopSimulator*, deque<DelayedCommand>>。
namespace {
thread_local std::deque<DelayedCommand> g_cmd_queue;
thread_local const ClosedLoopSimulator *g_last_sim = nullptr;
thread_local AimCommand g_active_cmd{};
}  // namespace

ClosedLoopSimulator::ClosedLoopSimulator(const SimConfig &config, ScenarioId scenario, uint32_t seed)
    : cfg_(config), scenario_(scenario), rng_(seed) {
    duration_s_ = (scenario_ == ScenarioId::COMPOSITE) ? 14.0 : 10.0;
    sim_time_ = 0.0;
    gimbal_ = GimbalState{};
    gimbal_.yaw = 0.0;
    gimbal_.pitch = -0.02;

    g_cmd_queue.clear();
    g_last_sim = this;
    g_active_cmd = AimCommand{};

    updateEnemyGroundTruth(0.0);
}

std::string ClosedLoopSimulator::scenarioName() const {
    switch (scenario_) {
        case ScenarioId::PATROL: return "patrol";
        case ScenarioId::SPIN_SLOW: return "spin_slow";
        case ScenarioId::SPIN_FAST_MOVE: return "spin_fast_move";
        case ScenarioId::COMPOSITE: return "composite";
    }
    return "unknown";
}

void ClosedLoopSimulator::updateEnemyGroundTruth(double t) {
    Eigen::Matrix<double, 13, 1> x = Eigen::Matrix<double, 13, 1>::Zero();
    occluded_ = false;

    // 统一采用真实步兵几何参数（双半径 + 高度偏置）
    constexpr double r1 = 0.26;
    constexpr double r2 = 0.22;
    constexpr double h1 = 0.03;
    constexpr double h2 = 0.00;
    constexpr double h3 = 0.03;
    constexpr double cz0 = 0.35;

    switch (scenario_) {
        case ScenarioId::PATROL: {
            // 场景 1：平滑往返平移巡逻，无自旋
            double cx = 4.0;
            double cy = 1.1 * std::sin(0.9 * t);
            double vy = 1.1 * 0.9 * std::cos(0.9 * t);
            x << cx, cy, cz0, 0.0, vy, 0.0, 0.0, 0.0, r1, r2, h1, h2, h3;
            break;
        }
        case ScenarioId::SPIN_SLOW: {
            // 场景 2：中速小陀螺 (3.5 rad/s) + 缓步漂移
            double cx = 4.2 + 0.35 * std::sin(0.5 * t);
            double vx = 0.35 * 0.5 * std::cos(0.5 * t);
            double cy = 0.6 * std::sin(0.6 * t);
            double vy = 0.6 * 0.6 * std::cos(0.6 * t);
            double vyaw = 3.5;
            double yaw = normalizeAngle(0.2 + vyaw * t);
            x << cx, cy, cz0, vx, vy, 0.0, yaw, vyaw, r1, r2, h1, h2, h3;
            break;
        }
        case ScenarioId::SPIN_FAST_MOVE: {
            // 场景 3：高速小陀螺 (-6.5 rad/s) + 2D 蛇皮机动
            double cx = 4.6 + 0.6 * std::sin(0.7 * t);
            double vx = 0.6 * 0.7 * std::cos(0.7 * t);
            double cy = 1.15 * std::sin(1.05 * t);
            double vy = 1.15 * 1.05 * std::cos(1.05 * t);
            double vyaw = -6.5;
            double yaw = normalizeAngle(-0.4 + vyaw * t);
            x << cx, cy, cz0, vx, vy, 0.0, yaw, vyaw, r1, r2, h1, h2, h3;
            break;
        }
        case ScenarioId::COMPOSITE: {
            // 场景 4：综合压力测试（阶段 1 远距慢旋 -> 阶段 2 遮挡 -> 阶段 3 高速反转 + 横移）
            double cx = 5.2 + 0.7 * std::cos(0.45 * t);
            double vx = -0.7 * 0.45 * std::sin(0.45 * t);
            double cy = 1.2 * std::sin(0.85 * t);
            double vy = 1.2 * 0.85 * std::cos(0.85 * t);
            double vyaw = (t < 6.0) ? 4.2 : -6.0;
            double yaw = (t < 6.0)
                             ? normalizeAngle(0.1 + 4.2 * t)
                             : normalizeAngle(0.1 + 4.2 * 6.0 - 6.0 * (t - 6.0));
            // 两段短暂遮挡窗口（各 0.30s），模拟柱子遮挡
            if ((t >= 4.2 && t <= 4.5) || (t >= 9.6 && t <= 9.9)) {
                occluded_ = true;
            }
            x << cx, cy, cz0, vx, vy, 0.0, yaw, vyaw, r1, r2, h1, h2, h3;
            break;
        }
    }

    enemy_gt_.x = x;
    enemy_gt_.timestamp = t;
    enemy_gt_.valid = true;
    enemy_gt_.converged = true;
}

std::vector<ClosedLoopSimulator::ArmorWorldGeom> ClosedLoopSimulator::computeEnemyArmors(
    const RobotState13D &state) const {
    std::vector<ArmorWorldGeom> armors;
    armors.reserve(4);
    const double tilt_rad = cfg_.armor_tilt_deg * M_PI / 180.0;
    const Eigen::Matrix3d rx_tilt =
        Eigen::AngleAxisd(tilt_rad, Eigen::Vector3d::UnitX()).toRotationMatrix();

    for (int id = 0; id < 4; ++id) {
        ArmorObsWorld obs = state.predictArmor(id, 0.0);
        const double a = obs.armor_yaw;
        // 装甲板局部坐标系 A（与 OpenCV 图像角点顺序一致）：
        //   Z_A = (cos a, sin a, 0)   指向车体内部（与相机光轴同向）
        //   Y_A = (0, 0, -1)          指向下方（与相机 Y 同向）
        //   X_A = (sin a, -cos a, 0)  指向相机视角右侧（与相机 X 同向）
        Eigen::Matrix3d r_base;
        r_base.col(0) = Eigen::Vector3d(std::sin(a), -std::cos(a), 0.0);
        r_base.col(1) = Eigen::Vector3d(0.0, 0.0, -1.0);
        r_base.col(2) = Eigen::Vector3d(std::cos(a), std::sin(a), 0.0);

        ArmorWorldGeom geom;
        geom.id = id;
        geom.center = obs.position;
        geom.r_world_armor = r_base * rx_tilt;
        geom.outward_normal = -geom.r_world_armor.col(2);
        geom.armor_yaw = a;
        armors.push_back(geom);
    }
    return armors;
}

cv::Mat ClosedLoopSimulator::renderCameraImage(const std::vector<ArmorWorldGeom> &armors,
                                               bool occluded) {
    cv::Mat img(cfg_.image_height, cfg_.image_width, CV_8UC3, cv::Scalar(16, 18, 22));

    // 计算世界系 -> 相机光学系变换
    const Eigen::Vector3d t_world_gimbal(0.0, 0.0, cfg_.gimbal_pivot_z_m);
    const Eigen::Matrix3d R_world_gimbal = gimbalToWorldRotation(gimbal_.yaw, gimbal_.pitch);
    const Eigen::Matrix3d R_gimbal_cam = cameraToGimbalRotation();

    const Eigen::Matrix3d R_world_cam = R_world_gimbal * R_gimbal_cam;
    const Eigen::Vector3d t_world_cam = t_world_gimbal + R_world_gimbal * cfg_.cam_in_gimbal;

    const Eigen::Matrix3d R_cam_world = R_world_cam.transpose();
    const Eigen::Vector3d t_cam_world = -R_cam_world * t_world_cam;

    const double fx = cfg_.camera_matrix.at<double>(0, 0);
    const double fy = cfg_.camera_matrix.at<double>(1, 1);
    const double cx_img = cfg_.camera_matrix.at<double>(0, 2);
    const double cy_img = cfg_.camera_matrix.at<double>(1, 2);

    auto projectPoint = [&](const Eigen::Vector3d &p_world, cv::Point2f &uv) -> bool {
        Eigen::Vector3d p_cam = R_cam_world * p_world + t_cam_world;
        if (p_cam.z() < 0.2) return false;
        uv.x = static_cast<float>(fx * p_cam.x() / p_cam.z() + cx_img);
        uv.y = static_cast<float>(fy * p_cam.y() / p_cam.z() + cy_img);
        return true;
    };

    // 绘制极淡的背景地面参考网格（低亮度，不触发二值化阈值）
    for (int gx = 2; gx <= 8; ++gx) {
        cv::Point2f p0, p1;
        if (projectPoint(Eigen::Vector3d(gx, -3.0, 0.0), p0) &&
            projectPoint(Eigen::Vector3d(gx, 3.0, 0.0), p1)) {
            cv::line(img, p0, p1, cv::Scalar(28, 30, 34), 1, cv::LINE_AA);
        }
    }
    for (int gy = -3; gy <= 3; ++gy) {
        cv::Point2f p0, p1;
        if (projectPoint(Eigen::Vector3d(2.0, gy, 0.0), p0) &&
            projectPoint(Eigen::Vector3d(8.0, gy, 0.0), p1)) {
            cv::line(img, p0, p1, cv::Scalar(28, 30, 34), 1, cv::LINE_AA);
        }
    }

    // 场景 3/4 加入少量背景干扰物（异色灯带 + 圆形反光点），检验颜色/长宽比筛选
    if (scenario_ == ScenarioId::SPIN_FAST_MOVE || scenario_ == ScenarioId::COMPOSITE) {
        cv::Scalar wrong_color = (cfg_.enemy_color == ArmorColor::RED)
                                     ? cv::Scalar(255, 80, 40)
                                     : cv::Scalar(40, 80, 255);
        cv::Point2f d0, d1;
        if (projectPoint(Eigen::Vector3d(6.5, -2.1, 0.8), d0) &&
            projectPoint(Eigen::Vector3d(6.5, -2.1, 0.65), d1)) {
            cv::line(img, d0, d1, wrong_color, 5, cv::LINE_AA);
        }
        cv::Point2f d2;
        if (projectPoint(Eigen::Vector3d(6.8, 1.9, 1.0), d2)) {
            cv::circle(img, d2, 8, cv::Scalar(210, 210, 220), -1, cv::LINE_AA);
        }
    }

    if (!occluded) {
        // 按深度由远到近绘制可见装甲板（简单画家算法）
        struct RenderItem {
            double depth;
            const ArmorWorldGeom *geom;
        };
        std::vector<RenderItem> visible;
        for (const auto &g : armors) {
            Eigen::Vector3d to_cam = (t_world_cam - g.center).normalized();
            double facing = g.outward_normal.dot(to_cam);
            if (facing > 0.28) {  // 法向朝向相机夹角 < ~73.7°
                double depth = (R_cam_world * g.center + t_cam_world).z();
                if (depth > 0.4) visible.push_back({depth, &g});
            }
        }
        std::sort(visible.begin(), visible.end(),
                  [](const RenderItem &a, const RenderItem &b) { return a.depth > b.depth; });

        const double hw = cfg_.armor_width_m * 0.5;
        const double hh = cfg_.armor_height_m * 0.5;
        const double plate_hw = cfg_.armor_hitbox_width_m * 0.52;
        const double plate_hh = cfg_.armor_hitbox_height_m * 0.5;

        cv::Scalar halo_color = (cfg_.enemy_color == ArmorColor::RED)
                                    ? cv::Scalar(20, 30, 245)
                                    : cv::Scalar(245, 50, 20);
        cv::Scalar core_color = (cfg_.enemy_color == ArmorColor::RED)
                                    ? cv::Scalar(120, 140, 255)
                                    : cv::Scalar(255, 160, 110);

        for (const auto &item : visible) {
            const auto &g = *item.geom;
            // 1. 绘制装甲板深灰色背板
            std::vector<cv::Point> plate_poly;
            const std::array<Eigen::Vector3d, 4> plate_local = {
                Eigen::Vector3d(-plate_hw, -plate_hh, 0.0),
                Eigen::Vector3d(plate_hw, -plate_hh, 0.0),
                Eigen::Vector3d(plate_hw, plate_hh, 0.0),
                Eigen::Vector3d(-plate_hw, plate_hh, 0.0),
            };
            bool all_ok = true;
            for (const auto &pl : plate_local) {
                cv::Point2f uv;
                if (!projectPoint(g.center + g.r_world_armor * pl, uv)) {
                    all_ok = false;
                    break;
                }
                plate_poly.emplace_back(cvRound(uv.x), cvRound(uv.y));
            }
            if (!all_ok) continue;
            cv::fillConvexPoly(img, plate_poly, cv::Scalar(42, 45, 50), cv::LINE_AA);
            cv::polylines(img, plate_poly, true, cv::Scalar(68, 72, 78), 1, cv::LINE_AA);

            // 2. 绘制左右发光灯条（精确对应 3D 角点 (-hw, ±hh, 0) 与 (+hw, ±hh, 0)）
            cv::Point2f lt, lb, rt, rb;
            if (projectPoint(g.center + g.r_world_armor * Eigen::Vector3d(-hw, -hh, 0.0), lt) &&
                projectPoint(g.center + g.r_world_armor * Eigen::Vector3d(-hw, hh, 0.0), lb) &&
                projectPoint(g.center + g.r_world_armor * Eigen::Vector3d(hw, -hh, 0.0), rt) &&
                projectPoint(g.center + g.r_world_armor * Eigen::Vector3d(hw, hh, 0.0), rb)) {
                double bar_len_px = cv::norm(lb - lt);
                auto drawExactBar = [&](const cv::Point2f &p_top, const cv::Point2f &p_bot) {
                    cv::Point2f dir = p_bot - p_top;
                    float len = static_cast<float>(cv::norm(dir));
                    if (len < 2.0f) return;
                    cv::Point2f perp(-dir.y / len, dir.x / len);
                    float hw_outer = std::max(1.6f, static_cast<float>(bar_len_px * 0.11));
                    float hw_inner = std::max(1.0f, static_cast<float>(bar_len_px * 0.06));
                    std::vector<cv::Point> q_out = {
                        cv::Point(cvRound(p_top.x - perp.x * hw_outer), cvRound(p_top.y - perp.y * hw_outer)),
                        cv::Point(cvRound(p_top.x + perp.x * hw_outer), cvRound(p_top.y + perp.y * hw_outer)),
                        cv::Point(cvRound(p_bot.x + perp.x * hw_outer), cvRound(p_bot.y + perp.y * hw_outer)),
                        cv::Point(cvRound(p_bot.x - perp.x * hw_outer), cvRound(p_bot.y - perp.y * hw_outer)),
                    };
                    std::vector<cv::Point> q_in = {
                        cv::Point(cvRound(p_top.x - perp.x * hw_inner), cvRound(p_top.y - perp.y * hw_inner)),
                        cv::Point(cvRound(p_top.x + perp.x * hw_inner), cvRound(p_top.y + perp.y * hw_inner)),
                        cv::Point(cvRound(p_bot.x + perp.x * hw_inner), cvRound(p_bot.y + perp.y * hw_inner)),
                        cv::Point(cvRound(p_bot.x - perp.x * hw_inner), cvRound(p_bot.y - perp.y * hw_inner)),
                    };
                    cv::fillConvexPoly(img, q_out, halo_color, cv::LINE_8);
                    cv::fillConvexPoly(img, q_in, core_color, cv::LINE_8);
                };
                drawExactBar(lt, lb);
                drawExactBar(rt, rb);
            }
        }
    } else {
        // 遮挡柱子效果
        cv::rectangle(img, cv::Rect(cfg_.image_width / 4, 0, cfg_.image_width / 2, cfg_.image_height),
                      cv::Scalar(35, 38, 42), -1);
    }

    // 轻量相机传感器噪声（不影响高亮度灯条二值化）
    cv::Mat noise(img.size(), CV_8SC3);
    cv::randn(noise, cv::Scalar::all(0), cv::Scalar::all(2.5));
    cv::Mat img_16s, out;
    img.convertTo(img_16s, CV_16SC3);
    cv::Mat noise_16s;
    noise.convertTo(noise_16s, CV_16SC3);
    img_16s += noise_16s;
    img_16s.convertTo(out, CV_8UC3);
    return out;
}

SimFrame ClosedLoopSimulator::captureFrame() {
    updateEnemyGroundTruth(sim_time_);
    auto armors = computeEnemyArmors(enemy_gt_);

    SimFrame frame;
    frame.timestamp = sim_time_;
    frame.gimbal = gimbal_;
    frame.ground_truth = enemy_gt_;
    frame.occluded = occluded_;
    frame.image_bgr = renderCameraImage(armors, occluded_);

    // 构造 --mode tracker_only 调试用带噪观测（仅包含面向相机的可见装甲板）
    if (!occluded_) {
        const Eigen::Vector3d t_world_gimbal(0.0, 0.0, cfg_.gimbal_pivot_z_m);
        const Eigen::Matrix3d R_world_gimbal = gimbalToWorldRotation(gimbal_.yaw, gimbal_.pitch);
        const Eigen::Vector3d t_world_cam = t_world_gimbal + R_world_gimbal * cfg_.cam_in_gimbal;

        std::normal_distribution<double> pos_noise(0.0, 0.015);
        std::normal_distribution<double> yaw_noise(0.0, 0.04);

        for (const auto &g : armors) {
            Eigen::Vector3d to_cam = (t_world_cam - g.center).normalized();
            if (g.outward_normal.dot(to_cam) > 0.30) {
                ArmorObsWorld obs;
                obs.position = g.center + Eigen::Vector3d(pos_noise(rng_), pos_noise(rng_), pos_noise(rng_));
                obs.armor_yaw = normalizeAngle(g.armor_yaw + yaw_noise(rng_));
                frame.noisy_world_obs.push_back(obs);
            }
        }
    }

    return frame;
}

void ClosedLoopSimulator::spawnBullet() {
    std::normal_distribution<double> v_noise(0.0, cfg_.bullet_speed_noise_std);
    double v0 = std::max(10.0, cfg_.bullet_speed_mps + v_noise(rng_));

    const Eigen::Vector3d t_world_gimbal(0.0, 0.0, cfg_.gimbal_pivot_z_m);
    const Eigen::Matrix3d R_world_gimbal = gimbalToWorldRotation(gimbal_.yaw, gimbal_.pitch);
    const Eigen::Vector3d dir_world = R_world_gimbal.col(0);

    BulletState b;
    b.pos = t_world_gimbal + R_world_gimbal * cfg_.muzzle_in_gimbal;
    b.vel = dir_world * v0;
    b.spawn_time = sim_time_;
    b.active = true;

    bullets_.push_back(b);
    last_fire_time_ = sim_time_;
    ++shots_fired_;
}

bool ClosedLoopSimulator::checkBulletHit(const Eigen::Vector3d &p0,
                                         const Eigen::Vector3d &p1,
                                         const std::vector<ArmorWorldGeom> &armors,
                                         int &hit_armor_id,
                                         Eigen::Vector3d &hit_pos) const {
    const double half_w = cfg_.armor_hitbox_width_m * 0.5;
    const double half_h = cfg_.armor_hitbox_height_m * 0.5;

    for (const auto &g : armors) {
        // 将弹丸线段转换到装甲板局部坐标系 A（Z_A 指向车体内部，从正面击中时 z_local 由负变正）
        Eigen::Matrix3d r_armor_world = g.r_world_armor.transpose();
        Eigen::Vector3d l0 = r_armor_world * (p0 - g.center);
        Eigen::Vector3d l1 = r_armor_world * (p1 - g.center);

        if (l0.z() <= 0.0 && l1.z() >= 0.0 && (l1.z() - l0.z()) > 1e-9) {
            double alpha = -l0.z() / (l1.z() - l0.z());
            Eigen::Vector3d l_hit = l0 + alpha * (l1 - l0);
            if (std::abs(l_hit.x()) <= half_w && std::abs(l_hit.y()) <= half_h) {
                hit_armor_id = g.id;
                hit_pos = p0 + alpha * (p1 - p0);
                return true;
            }
        }
    }
    return false;
}

void ClosedLoopSimulator::stepBullets(double dt) {
    auto accel = [&](const Eigen::Vector3d &v) -> Eigen::Vector3d {
        double speed = v.norm();
        return -cfg_.air_drag_k * speed * v + Eigen::Vector3d(0.0, 0.0, -cfg_.gravity_mps2);
    };

    auto armors = computeEnemyArmors(enemy_gt_);

    for (auto &b : bullets_) {
        if (!b.active) continue;
        Eigen::Vector3d p0 = b.pos;

        // RK4 积分（含重力与二次空气阻力）
        Eigen::Vector3d k1_p = b.vel;
        Eigen::Vector3d k1_v = accel(b.vel);

        Eigen::Vector3d k2_p = b.vel + 0.5 * dt * k1_v;
        Eigen::Vector3d k2_v = accel(b.vel + 0.5 * dt * k1_v);

        Eigen::Vector3d k3_p = b.vel + 0.5 * dt * k2_v;
        Eigen::Vector3d k3_v = accel(b.vel + 0.5 * dt * k2_v);

        Eigen::Vector3d k4_p = b.vel + dt * k3_v;
        Eigen::Vector3d k4_v = accel(b.vel + dt * k3_v);

        b.pos += (dt / 6.0) * (k1_p + 2.0 * k2_p + 2.0 * k3_p + k4_p);
        b.vel += (dt / 6.0) * (k1_v + 2.0 * k2_v + 2.0 * k3_v + k4_v);

        int hit_id = -1;
        Eigen::Vector3d hit_pos;
        if (checkBulletHit(p0, b.pos, armors, hit_id, hit_pos)) {
            b.active = false;
            ++hits_;
            hit_events_.push_back(HitEvent{sim_time_, hit_id, hit_pos});
            continue;
        }

        // 出界或落地回收
        if (b.pos.z() < 0.0 || b.pos.norm() > 15.0 || (sim_time_ - b.spawn_time) > 1.5) {
            b.active = false;
        }
    }

    bullets_.erase(
        std::remove_if(bullets_.begin(), bullets_.end(), [](const BulletState &b) { return !b.active; }),
        bullets_.end());
}

void ClosedLoopSimulator::step(const AimCommand &cmd) {
    if (g_last_sim != this) {
        g_cmd_queue.clear();
        g_last_sim = this;
        g_active_cmd = AimCommand{};
    }

    // 模拟真实系统延迟（视觉推理 + 串口通信 + 下位机响应）
    g_cmd_queue.push_back(DelayedCommand{sim_time_ + cfg_.system_latency_s, cmd});

    const double frame_dt = 1.0 / cfg_.vision_fps;
    const int substeps = std::max(1, static_cast<int>(std::round(cfg_.physics_hz / cfg_.vision_fps)));
    const double dt = frame_dt / static_cast<double>(substeps);

    for (int s = 0; s < substeps; ++s) {
        sim_time_ += dt;

        while (!g_cmd_queue.empty() && g_cmd_queue.front().apply_time <= sim_time_ + 1e-9) {
            g_active_cmd = g_cmd_queue.front().cmd;
            g_cmd_queue.pop_front();
        }

        // 云台动力学更新（比例跟踪 + 角速度限幅）
        if (g_active_cmd.valid_target) {
            double yaw_err = normalizeAngle(g_active_cmd.target_yaw - gimbal_.yaw);
            double pitch_err = g_active_cmd.target_pitch - gimbal_.pitch;

            gimbal_.yaw_vel = std::clamp(cfg_.gimbal_kp * yaw_err,
                                         -cfg_.gimbal_max_yaw_rate_rps,
                                         cfg_.gimbal_max_yaw_rate_rps);
            gimbal_.pitch_vel = std::clamp(cfg_.gimbal_kp * pitch_err,
                                           -cfg_.gimbal_max_pitch_rate_rps,
                                           cfg_.gimbal_max_pitch_rate_rps);

            gimbal_.yaw = normalizeAngle(gimbal_.yaw + gimbal_.yaw_vel * dt);
            gimbal_.pitch = std::clamp(gimbal_.pitch + gimbal_.pitch_vel * dt, -0.55, 0.65);
        } else {
            gimbal_.yaw_vel *= 0.9;
            gimbal_.pitch_vel *= 0.9;
        }
        gimbal_.timestamp = sim_time_;

        // 敌方步兵真值步进
        updateEnemyGroundTruth(sim_time_);

        // 发射机构判定（遵循射频冷却）
        if (g_active_cmd.valid_target && g_active_cmd.fire &&
            (sim_time_ - last_fire_time_) >= cfg_.fire_cooldown_s - 1e-9) {
            spawnBullet();
        }

        // 弹丸 RK4 步进与 3D 击打判定
        stepBullets(dt);
    }
}

cv::Mat ClosedLoopSimulator::renderHud(const SimFrame &frame,
                                       const std::vector<ArmorDetection> &detections,
                                       const RobotState13D &est_state,
                                       const AimCommand &cmd) const {
    const int map_w = 420;
    const int h = frame.image_bgr.rows;
    const int cam_w = frame.image_bgr.cols;

    cv::Mat canvas(h, cam_w + map_w, CV_8UC3, cv::Scalar(18, 20, 24));
    cv::Mat left = canvas(cv::Rect(0, 0, cam_w, h));
    frame.image_bgr.copyTo(left);

    // 1. 左侧：绘制检测框与角点
    for (const auto &det : detections) {
        for (int i = 0; i < 4; ++i) {
            cv::line(left, det.corners[i], det.corners[(i + 1) % 4], cv::Scalar(0, 255, 120), 2, cv::LINE_AA);
            cv::circle(left, det.corners[i], 3, cv::Scalar(0, 220, 255), -1, cv::LINE_AA);
        }
    }

    // 绘制相机中心准星
    cv::Point center(cam_w / 2, h / 2);
    cv::line(left, center - cv::Point(14, 0), center + cv::Point(14, 0), cv::Scalar(180, 220, 180), 1);
    cv::line(left, center - cv::Point(0, 14), center + cv::Point(0, 14), cv::Scalar(180, 220, 180), 1);

    // 左上角遥测信息
    std::ostringstream oss;
    oss << std::fixed << std::setprecision(2)
        << "Scenario: " << scenarioName() << " | t=" << frame.timestamp << "s"
        << " | Shots=" << shots_fired_ << " Hits=" << hits_
        << " (" << (shots_fired_ > 0 ? 100.0 * hits_ / shots_fired_ : 0.0) << "%)";
    cv::putText(left, oss.str(), cv::Point(14, 28), cv::FONT_HERSHEY_SIMPLEX, 0.62,
                cv::Scalar(230, 240, 250), 2, cv::LINE_AA);

    std::ostringstream oss2;
    oss2 << std::fixed << std::setprecision(2)
         << "Gimbal(deg): Y=" << (frame.gimbal.yaw * 180.0 / M_PI)
         << " P=" << (frame.gimbal.pitch * 180.0 / M_PI)
         << " | Fire=" << (cmd.fire ? "YES" : "NO")
         << " | TOF=" << (cmd.predicted_tof * 1000.0) << "ms";
    cv::putText(left, oss2.str(), cv::Point(14, 54), cv::FONT_HERSHEY_SIMPLEX, 0.56,
                cmd.fire ? cv::Scalar(80, 255, 120) : cv::Scalar(200, 200, 200), 1, cv::LINE_AA);

    // 2. 右侧：俯视 2D 战术雷达图（X 向上，Y 向左）
    cv::Mat right = canvas(cv::Rect(cam_w, 0, map_w, h));
    right.setTo(cv::Scalar(22, 24, 28));

    auto worldToMap = [&](double wx, double wy) -> cv::Point {
        double scale = 82.0;  // px per meter
        int px = map_w / 2 - static_cast<int>(std::round(wy * scale));
        int py = h - 60 - static_cast<int>(std::round(wx * scale));
        return cv::Point(px, py);
    };

    // 距离圆环
    for (int r = 1; r <= 7; ++r) {
        cv::circle(right, worldToMap(0, 0), r * 82, cv::Scalar(40, 44, 50), 1, cv::LINE_AA);
    }

    // 己方枪管朝向
    cv::Point origin = worldToMap(0, 0);
    cv::Point muzzle_end = worldToMap(std::cos(frame.gimbal.yaw) * 0.8, std::sin(frame.gimbal.yaw) * 0.8);
    cv::circle(right, origin, 7, cv::Scalar(255, 200, 80), -1, cv::LINE_AA);
    cv::line(right, origin, muzzle_end, cv::Scalar(255, 220, 100), 2, cv::LINE_AA);

    // 敌方真值（绿色）
    cv::Point gt_c = worldToMap(frame.ground_truth.x(0), frame.ground_truth.x(1));
    cv::circle(right, gt_c, 4, cv::Scalar(80, 230, 100), -1, cv::LINE_AA);
    for (int id = 0; id < 4; ++id) {
        auto a = frame.ground_truth.predictArmor(id, 0.0);
        cv::circle(right, worldToMap(a.position.x(), a.position.y()), 5, cv::Scalar(60, 220, 90), 2, cv::LINE_AA);
    }

    // EKF 估计（青色）
    if (est_state.valid) {
        cv::Point est_c = worldToMap(est_state.x(0), est_state.x(1));
        cv::drawMarker(right, est_c, cv::Scalar(255, 220, 0), cv::MARKER_CROSS, 12, 2);
        for (int id = 0; id < 4; ++id) {
            auto a = est_state.predictArmor(id, 0.0);
            cv::circle(right, worldToMap(a.position.x(), a.position.y()), 4, cv::Scalar(255, 220, 0), 1, cv::LINE_AA);
        }
    }

    // 预测瞄准点（洋红色）
    if (cmd.valid_target) {
        cv::drawMarker(right, worldToMap(cmd.aim_point_world.x(), cmd.aim_point_world.y()),
                       cv::Scalar(255, 80, 255), cv::MARKER_TILTED_CROSS, 12, 2);
    }

    // 飞行弹丸（黄点）
    for (const auto &b : bullets_) {
        cv::circle(right, worldToMap(b.pos.x(), b.pos.y()), 3, cv::Scalar(40, 230, 255), -1, cv::LINE_AA);
    }

    cv::putText(right, "Top-Down Tactical View", cv::Point(16, 28), cv::FONT_HERSHEY_SIMPLEX, 0.62,
                cv::Scalar(220, 220, 220), 2, cv::LINE_AA);
    cv::putText(right, "Green: GT | Cyan: EKF | Pink: Aim", cv::Point(16, 52), cv::FONT_HERSHEY_SIMPLEX,
                0.48, cv::Scalar(180, 185, 195), 1, cv::LINE_AA);

    return canvas;
}

}  // namespace rm_capstone
