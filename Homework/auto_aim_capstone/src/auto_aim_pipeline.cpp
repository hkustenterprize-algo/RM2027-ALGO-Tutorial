#include "auto_aim_capstone/auto_aim_pipeline.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <opencv2/calib3d.hpp>
#include <opencv2/imgproc.hpp>

namespace rm_capstone {

// ============================================================================
// 框架已提供的构造、重置与串联流程（学生无需修改此部分，专注补全 Task 01 ~ Task 05）
// ============================================================================

AutoAimPipeline::AutoAimPipeline(const SimConfig &config)
    : cfg_(config),
      ekf_(transitionFunction,
           makeMeasurementFunction(0),
           transitionJacobian,
           nullptr) {
    // 单板/双板 EKF 噪声配置（参考 Lecture5 / HW5，学生可根据需要微调）
    single_armor_cfg_.P = StateMat::Identity() * 0.5;
    single_armor_cfg_.P(6, 6) = 0.5;
    single_armor_cfg_.P(7, 7) = 4.0;
    single_armor_cfg_.P(8, 8) = 0.04;
    single_armor_cfg_.P(9, 9) = 0.04;

    single_armor_cfg_.Q = StateMat::Zero();
    single_armor_cfg_.Q(0, 0) = 0.05;
    single_armor_cfg_.Q(1, 1) = 0.05;
    single_armor_cfg_.Q(2, 2) = 0.02;
    single_armor_cfg_.Q(3, 3) = 4.0;
    single_armor_cfg_.Q(4, 4) = 4.0;
    single_armor_cfg_.Q(5, 5) = 0.5;
    single_armor_cfg_.Q(6, 6) = 0.1;
    single_armor_cfg_.Q(7, 7) = 18.0;
    single_armor_cfg_.Q(8, 8) = 1e-4;
    single_armor_cfg_.Q(9, 9) = 1e-4;
    single_armor_cfg_.Q(10, 10) = 1e-4;
    single_armor_cfg_.Q(11, 11) = 1e-4;
    single_armor_cfg_.Q(12, 12) = 1e-4;

    single_armor_cfg_.R = MeasMat::Zero();
    single_armor_cfg_.R(0, 0) = 0.0025;
    single_armor_cfg_.R(1, 1) = 0.0025;
    single_armor_cfg_.R(2, 2) = 0.0025;
    single_armor_cfg_.R(3, 3) = 0.025;

    double_armor_cfg_ = single_armor_cfg_;
    double_armor_cfg_.R(0, 0) = 0.0016;
    double_armor_cfg_.R(1, 1) = 0.0016;
    double_armor_cfg_.R(2, 2) = 0.0016;
    double_armor_cfg_.R(3, 3) = 0.015;

    reset();
}

void AutoAimPipeline::reset() {
    robot_state_ = RobotState13D{};
    last_update_time_ = -1.0;
    last_obs_time_ = -1.0;
    last_selected_armor_id_ = -1;
}

AutoAimPipeline::StateVec AutoAimPipeline::transitionFunction(const StateVec &x, double dt) {
    StateVec next = x;
    next(0) += x(3) * dt;
    next(1) += x(4) * dt;
    next(2) += x(5) * dt;
    next(6) += x(7) * dt;
    return next;
}

AutoAimPipeline::StateMat AutoAimPipeline::transitionJacobian(const StateVec & /*x*/, double dt) {
    StateMat F = StateMat::Identity();
    F(0, 3) = dt;
    F(1, 4) = dt;
    F(2, 5) = dt;
    F(6, 7) = dt;
    return F;
}

SimpleEKF<13, 4>::MeasurementFunction AutoAimPipeline::makeMeasurementFunction(int armor_id) {
    return [armor_id](const StateVec &x) -> MeasVec {
        const double r_id = (armor_id % 2 == 0) ? x(8) : x(9);
        const double z_id = (armor_id == 0) ? x(2) : (x(2) + x(9 + armor_id));
        const double armor_yaw = x(6) + armor_id * M_PI / 2.0;

        MeasVec z;
        z(0) = x(0) - r_id * std::cos(armor_yaw);
        z(1) = x(1) - r_id * std::sin(armor_yaw);
        z(2) = z_id;
        z(3) = armor_yaw;
        return z;
    };
}

void AutoAimPipeline::initTracker(const ArmorObsWorld &first_obs, double timestamp) {
    constexpr double init_r = 0.24;
    StateVec x0 = StateVec::Zero();
    x0(0) = first_obs.position.x() + init_r * std::cos(first_obs.armor_yaw);
    x0(1) = first_obs.position.y() + init_r * std::sin(first_obs.armor_yaw);
    x0(2) = first_obs.position.z();
    x0(6) = normalizeAngle(first_obs.armor_yaw);
    x0(7) = 0.0;
    x0(8) = init_r;
    x0(9) = init_r;
    x0(10) = 0.0;
    x0(11) = 0.0;
    x0(12) = 0.0;

    ekf_.init(x0, single_armor_cfg_);
    robot_state_.x = x0;
    robot_state_.timestamp = timestamp;
    robot_state_.valid = true;
    robot_state_.converged = false;
    robot_state_.tracking_frames = 1;
    last_update_time_ = timestamp;
    last_obs_time_ = timestamp;
}

AimCommand AutoAimPipeline::processFrame(const cv::Mat &image_bgr,
                                         const GimbalState &gimbal,
                                         std::vector<ArmorDetection> *out_detections,
                                         std::vector<ArmorObsWorld> *out_world_obs) {
    // 1. 装甲板检测
    auto detections = detectArmors(image_bgr);
    if (out_detections) *out_detections = detections;

    // 2. PnP 解算 + 3. 坐标变换到世界系
    std::vector<ArmorObsWorld> world_obs;
    world_obs.reserve(detections.size());
    for (const auto &det : detections) {
        ArmorPoseCam pose_cam = solveArmorPnP(det);
        if (!pose_cam.valid) continue;
        world_obs.push_back(transformToWorld(pose_cam, gimbal));
    }
    if (out_world_obs) *out_world_obs = world_obs;

    // 4. 整车 EKF 更新 + 5. 弹道解算与火控决策
    return processWorldObservations(world_obs, gimbal);
}

AimCommand AutoAimPipeline::processWorldObservations(const std::vector<ArmorObsWorld> &world_obs,
                                                     const GimbalState &gimbal) {
    updateWholeVehicleEKF(world_obs, gimbal.timestamp);
    return computeAimCommand(gimbal);
}

// ============================================================================
// ==================== 以下为学生需要补全的 5 个核心任务 ====================
// ============================================================================

// ----------------------------------------------------------------------------
// Task 01：传统视觉装甲板检测（参考 Lecture 4.2 trad_detector）
// 目标：从 BGR 图像中检测敌方颜色（cfg_.enemy_color）的装甲板，输出 4 个有序角点：
//       corners[0]=左上, corners[1]=右上, corners[2]=右下, corners[3]=左下
// 提示步骤：
//   1) 灰度化 + 二值化（例如阈值 180~210）提取高亮区域；
//   2) cv::findContours + cv::minAreaRect 提取候选灯条，按长宽比/竖直倾角筛选，
//      并在原图灯条 ROI 内比较 R 与 B 通道均值以过滤异色干扰灯条；
//   3) 将同色候选灯条按 x 从左到右排序，两两配对检查：
//      - 长度比接近 1（如 min/max > 0.65）
//      - 中心高度差较小、两灯条倾角差较小
//      - 装甲板宽高比（灯条中心距 / 平均灯条长）在合理范围内（约 1.5 ~ 3.8）
//   4) 按 [左灯条上端, 右灯条上端, 右灯条下端, 左灯条下端] 写入 ArmorDetection。
// ----------------------------------------------------------------------------
std::vector<ArmorDetection> AutoAimPipeline::detectArmors(const cv::Mat &image_bgr) const {
    // TODO(Task 01): 实现灯条提取与装甲板配对
    (void)image_bgr;
    return {};
}

// ----------------------------------------------------------------------------
// Task 02：单块装甲板 solvePnP 3D 位姿解算（参考 Lecture 4.4 / HW4）
// 目标：根据 4 个有序角点与 cfg_.armor_width_m / cfg_.armor_height_m 调用
//       cv::solvePnP(..., cv::SOLVEPNP_IPPE)，返回相机光学系下的 (tvec, rmat)。
//       （注意：装甲板是 0.135m x 0.055m 的矩形而非正方形，请使用 SOLVEPNP_IPPE 而非 SOLVEPNP_IPPE_SQUARE）
// 注意装甲板局部系角点 3D 坐标约定（与仿真器渲染完全一致）：
//   0 (左上): (-W/2, -H/2, 0)
//   1 (右上): (+W/2, -H/2, 0)
//   2 (右下): (+W/2, +H/2, 0)
//   3 (左下): (-W/2, +H/2, 0)
// 提示：
//   - 平面小矩形在远距离存在 IPPE 双解歧义（镜像翻转导致 armor_yaw 跳变），
//     强烈推荐使用 cv::solvePnPGeneric(..., cv::SOLVEPNP_IPPE) 获取两个候选解，
//     并利用 RM 装甲板 15° 内倾先验（相机系 Y 向下，正确解满足 R_cam_armor(1, 2) ≈ -sin(15°)）消歧！
//   - 用 cv::Rodrigues 将 rvec 转为 3x3 旋转矩阵；
//   - 可用 cv::projectPoints 计算重投影误差并剔除异常解（如 depth <= 0.3 或误差 > 10 px）。
// ----------------------------------------------------------------------------
ArmorPoseCam AutoAimPipeline::solveArmorPnP(const ArmorDetection &det) const {
    // TODO(Task 02): 构造 3D 物体点并调用 cv::solvePnP 解算位姿
    (void)det;
    ArmorPoseCam pose;
    pose.valid = false;
    return pose;
}

// ----------------------------------------------------------------------------
// Task 03：SE(3) 坐标变换（参考 Lecture 3 / HW3）
// 目标：将相机光学系下的装甲板位姿 (pose_cam.tvec, pose_cam.rmat) 变换至世界系 (FLU)，
//       计算世界系 3D 位置与 armor_yaw。
// 坐标系变换链：
//   p_gimbal = R_gimbal_cam * p_cam + cfg_.cam_in_gimbal
//   p_world  = t_world_gimbal + R_world_gimbal * p_gimbal
//   R_world_armor = R_world_gimbal * R_gimbal_cam * pose_cam.rmat
//   其中：
//     t_world_gimbal = (0, 0, cfg_.gimbal_pivot_z_m)
//     R_world_gimbal = gimbalToWorldRotation(gimbal.yaw, gimbal.pitch)
//     R_gimbal_cam   = cameraToGimbalRotation()
//   armor_yaw 提取：
//     装甲板局部系 +Z 轴指向车体内部（与法向相反），其在世界系下的水平投影即为
//     (cos(armor_yaw), sin(armor_yaw))，故：
//     z_axis_world = R_world_armor.col(2)
//     armor_yaw    = std::atan2(z_axis_world.y(), z_axis_world.x())
// ----------------------------------------------------------------------------
ArmorObsWorld AutoAimPipeline::transformToWorld(const ArmorPoseCam &pose_cam,
                                                const GimbalState &gimbal) const {
    // TODO(Task 03): 实现相机系 -> 云台系 -> 世界系坐标与朝向角变换
    (void)pose_cam;
    (void)gimbal;
    return ArmorObsWorld{};
}

// ----------------------------------------------------------------------------
// Task 04：13 维整车 EKF 追踪（参考 Lecture 5 / HW5）
// 目标：维护 13 维整车状态 [cx, cy, cz, vx, vy, vz, yaw, vyaw, r1, r2, h1, h2, h3]
// 要求：
//   1) 若当前未初始化且 obs_list 非空，调用 initTracker(obs_list[0], timestamp)；
//   2) 若本帧 obs_list 为空（如短暂遮挡丢帧）：
//      - 若距离上次观测 < 0.6s，可仅调用 ekf_.predict(dt) 保持惯性滑行预测；
//      - 否则标记 robot_state_.valid = false 等待重新初始化；
//   3) 若本帧 obs_list 非空：
//      - 仅执行一次 ekf_.predict(dt)；
//      - 对每块观测装甲板，在 predicted_armors[0..3] 中寻找 |angle_diff| 最小的 best_id，
//        做角度解缠 aligned_yaw = pred_yaw - best_angle_diff；
//      - 绑定 makeMeasurementFunction(best_id)，按单/双板切换 Q/R，调用 ekf_.update(...)；
//   4) 状态归一化（normalizeAngle(x(6))）、几何限幅（r1, r2 ∈ [0.18, 0.42]，h1..h3 ∈ [-0.15, 0.15]）
//      与发散熔断（|vx|,|vy| > 10 或 |vyaw| > 20 时重新初始化）；
//   5) 更新 robot_state_.x / timestamp / tracking_frames / converged（例如 tracking_frames >= 8）。
// ----------------------------------------------------------------------------
void AutoAimPipeline::updateWholeVehicleEKF(const std::vector<ArmorObsWorld> &obs_list,
                                            double timestamp) {
    // TODO(Task 04): 实现 13 维整车 EKF 追踪与遮挡滑行
    (void)obs_list;
    (void)timestamp;
}

// ----------------------------------------------------------------------------
// Task 05（辅助）：重力 + 二次空气阻力弹道迭代解算
// 输入：目标相对枪口的水平距离 horiz_dist (>0) 与高度差 delta_z = z_target - z_muzzle
// 输出：所需枪管仰角 out_pitch (rad, 向上为正) 与估算飞行时间 out_tof (s)
// 提示（经典 RM 迭代打靶法 / 解析近似法均可）：
//   方法 A（精确迭代打靶）：
//     初始令 pitch = atan2(delta_z, horiz_dist)，迭代 8~12 次：
//       用当前 pitch 和 cfg_.bullet_speed_mps、cfg_.air_drag_k、cfg_.gravity_mps2
//       前向积分（或解析空气阻力公式）算弹丸飞到水平距离 horiz_dist 时的高度 z_hit 和飞行时间 tof，
//       根据高度误差 dz = delta_z - z_hit 修正 pitch += atan2(dz, horiz_dist)（或牛顿法）。
//   方法 B（解析水平阻力近似）：
//     t_fly = (exp(k * horiz_dist) - 1) / (k * v0 * cos(pitch))
//     z_hit = v0 * sin(pitch) * t_fly - 0.5 * g * t_fly^2
//     迭代修正 pitch 直至 |delta_z - z_hit| < 1e-4。
// ----------------------------------------------------------------------------
bool AutoAimPipeline::solveBallisticPitch(double horiz_dist,
                                          double delta_z,
                                          double &out_pitch,
                                          double &out_tof) const {
    // TODO(Task 05a): 实现重力 + 空气阻力弹道解算
    if (horiz_dist < 0.2) return false;
    out_pitch = std::atan2(delta_z, horiz_dist);
    out_tof = horiz_dist / std::max(1.0, cfg_.bullet_speed_mps);
    return true;
}

// ----------------------------------------------------------------------------
// Task 05（主控）：延迟与飞行时间预测、最优装甲板选择与火控门控
// 目标：基于 robot_state_ 与当前 gimbal 输出 AimCommand：
//   1) 若 !robot_state_.valid，返回 valid_target = false；
//   2) 结合系统延迟 cfg_.system_latency_s 与弹丸飞行时间 t_fly，迭代估算总提前量：
//        t_total = cfg_.system_latency_s + t_fly
//      （可先用当前车体中心距离初始化 t_fly，迭代 3~5 次收敛）；
//   3) 在未来时刻 t + t_total 预测 4 块装甲板位置，选择最适合击打的装甲板：
//      - 计算每块装甲板外法向与瞄准方向的夹角（facing_angle）；
//      - 选择最朝向己方的装甲板（也可加入迟滞避免边界抖动，或在高速小陀螺时采用中心等待策略）；
//   4) 调用 solveBallisticPitch() 计算该装甲板相对枪口的目标 target_yaw 与 target_pitch；
//   5) 火控门控判定 cmd.fire：
//      - EKF 已收敛（robot_state_.converged）；
//      - 当前云台角度与目标角度误差足够小（例如 yaw/pitch 误差对应到目标距离上的落点偏差 < 装甲板半宽）；
//      - 目标装甲板朝向角满足可击打条件（例如 |facing_angle| < 42°）。
// ----------------------------------------------------------------------------
AimCommand AutoAimPipeline::computeAimCommand(const GimbalState &gimbal) {
    // TODO(Task 05b): 实现提前量迭代预测、最优装甲板选择与火控开火决策
    (void)gimbal;
    AimCommand cmd;
    cmd.valid_target = false;
    cmd.fire = false;
    return cmd;
}

}  // namespace rm_capstone
