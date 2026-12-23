#pragma once

#include <Eigen/Dense>
#include <array>
#include <cmath>
#include <opencv2/core.hpp>
#include <string>
#include <vector>

namespace rm_capstone {

inline double normalizeAngle(double angle) {
    while (angle > M_PI) angle -= 2.0 * M_PI;
    while (angle < -M_PI) angle += 2.0 * M_PI;
    return angle;
}

enum class ArmorColor { RED = 0, BLUE = 1 };

/// 仿真与系统标定配置参数（从 config/sim_config.yaml 加载）
struct SimConfig {
    int image_width = 960;
    int image_height = 720;
    cv::Mat camera_matrix = (cv::Mat_<double>(3, 3) << 960.0, 0.0, 480.0,
                                                       0.0, 960.0, 360.0,
                                                       0.0, 0.0, 1.0);
    cv::Mat dist_coeffs = cv::Mat::zeros(1, 5, CV_64F);

    double armor_width_m = 0.135;
    double armor_height_m = 0.055;
    double armor_hitbox_width_m = 0.140;
    double armor_hitbox_height_m = 0.125;
    double armor_tilt_deg = 15.0;

    double gimbal_pivot_z_m = 0.45;
    Eigen::Vector3d cam_in_gimbal{0.08, 0.0, 0.06};
    Eigen::Vector3d muzzle_in_gimbal{0.22, 0.0, 0.0};

    double bullet_speed_mps = 24.0;
    double bullet_speed_noise_std = 0.15;
    double gravity_mps2 = 9.81;
    double air_drag_k = 0.019;
    double fire_cooldown_s = 0.10;
    double system_latency_s = 0.055;

    double vision_fps = 60.0;
    double physics_hz = 1000.0;
    double gimbal_max_yaw_rate_rps = 8.0;
    double gimbal_max_pitch_rate_rps = 6.0;
    double gimbal_kp = 18.0;

    ArmorColor enemy_color = ArmorColor::RED;

    static SimConfig loadFromYaml(const std::string &yaml_path);
};

/// 己方云台当前编码器/IMU 状态（世界系 FLU：yaw 逆时针为正，pitch 仰角向上为正）
struct GimbalState {
    double timestamp = 0.0;
    double yaw = 0.0;        // rad, CCW positive around +Z_world
    double pitch = 0.0;      // rad, elevation positive UP
    double yaw_vel = 0.0;    // rad/s
    double pitch_vel = 0.0;  // rad/s
};

/// 图像检测输出的单块装甲板（4 个有序角点：0 左上, 1 右上, 2 右下, 3 左下）
struct ArmorDetection {
    std::array<cv::Point2f, 4> corners;
    ArmorColor color = ArmorColor::RED;
    double confidence = 1.0;
};

/// PnP 解算得到的相机光学系下 3D 位姿（OpenCV 光学系：X右, Y下, Z前）
struct ArmorPoseCam {
    Eigen::Vector3d tvec = Eigen::Vector3d::Zero();
    Eigen::Matrix3d rmat = Eigen::Matrix3d::Identity();
    double reprojection_error_px = 0.0;
    bool valid = false;
};

/// 变换到世界系（FLU）后的单块装甲板 4 维观测量 [ax, ay, az, armor_yaw]
struct ArmorObsWorld {
    Eigen::Vector3d position = Eigen::Vector3d::Zero();
    double armor_yaw = 0.0;  // rad, 满足 ax = cx - r*cos(armor_yaw), ay = cy - r*sin(armor_yaw)

    Eigen::Vector4d toVector4d() const {
        return Eigen::Vector4d(position.x(), position.y(), position.z(), armor_yaw);
    }
};

/// 13 维整车估计状态（与 Lecture5 / HW5 完全一致）
/// [0..2]: cx, cy, cz
/// [3..5]: vx, vy, vz
/// [6..7]: yaw, vyaw
/// [8..9]: r1, r2
/// [10..12]: h1, h2, h3 (相对 0 号板高度偏置)
struct RobotState13D {
    Eigen::Matrix<double, 13, 1> x = Eigen::Matrix<double, 13, 1>::Zero();
    double timestamp = 0.0;
    bool valid = false;
    bool converged = false;
    int tracking_frames = 0;

    /// 计算第 armor_id (0..3) 块装甲板在 dt 秒后的世界系位置与朝向角
    ArmorObsWorld predictArmor(int armor_id, double dt = 0.0) const {
        double cx = x(0) + x(3) * dt;
        double cy = x(1) + x(4) * dt;
        double cz = x(2) + x(5) * dt;
        double yaw_t = normalizeAngle(x(6) + x(7) * dt);
        double a_yaw = normalizeAngle(yaw_t + armor_id * M_PI / 2.0);
        double r = (armor_id % 2 == 0) ? x(8) : x(9);
        double z = (armor_id == 0) ? cz : (cz + x(9 + armor_id));
        ArmorObsWorld obs;
        obs.position = Eigen::Vector3d(cx - r * std::cos(a_yaw), cy - r * std::sin(a_yaw), z);
        obs.armor_yaw = a_yaw;
        return obs;
    }
};

/// 自瞄输出给下位机云台与发射机构的控制指令
struct AimCommand {
    double target_yaw = 0.0;    // rad, 世界系目标偏航角
    double target_pitch = 0.0;  // rad, 世界系目标仰角（向上为正）
    bool valid_target = false;  // 是否锁定有效目标
    bool fire = false;          // 是否请求发射弹丸
    int selected_armor_id = -1; // 当前选中击打的装甲板 ID (0..3)
    double predicted_tof = 0.0; // 估算的弹丸飞行时间 (s)
    Eigen::Vector3d aim_point_world = Eigen::Vector3d::Zero();
};

/// 仿真器返回的每帧观测输入
struct SimFrame {
    double timestamp = 0.0;
    cv::Mat image_bgr;
    GimbalState gimbal;
    // 仅供 --mode tracker_only 调试模式使用的带噪世界系装甲板观测
    std::vector<ArmorObsWorld> noisy_world_obs;
    // 仅供评测日志记录的真值（学生流水线严禁读取此字段）
    RobotState13D ground_truth;
    bool occluded = false;
};

/// 单场景评测统计指标
struct ScenarioMetrics {
    std::string scenario_name;
    int total_frames = 0;
    int visible_frames = 0;
    int detected_frames = 0;
    int shots_fired = 0;
    int hits = 0;
    double hit_rate = 0.0;
    double detection_rate = 0.0;
    double ekf_pos_rmse_m = 0.0;
    double ekf_vyaw_rmse_rps = 0.0;
    double mean_aim_error_deg = 0.0;
    double score = 0.0;
    bool passed = false;
};

/// 工具函数：根据 (yaw, pitch) 构造 gimbal_pitch -> world 的旋转矩阵
/// 约定：yaw 绕 +Z 逆时针为正，pitch 仰角向上为正 -> R = Rz(yaw) * Ry(-pitch)
inline Eigen::Matrix3d gimbalToWorldRotation(double yaw, double pitch) {
    Eigen::AngleAxisd rz(yaw, Eigen::Vector3d::UnitZ());
    Eigen::AngleAxisd ry(-pitch, Eigen::Vector3d::UnitY());
    return (rz * ry).toRotationMatrix();
}

/// 工具函数：camera_optical (X右, Y下, Z前) -> gimbal_pitch (X前, Y左, Z上) 的固定旋转矩阵
inline Eigen::Matrix3d cameraToGimbalRotation() {
    Eigen::Matrix3d R;
    R <<  0.0,  0.0, 1.0,
         -1.0,  0.0, 0.0,
          0.0, -1.0, 0.0;
    return R;
}

}  // namespace rm_capstone
