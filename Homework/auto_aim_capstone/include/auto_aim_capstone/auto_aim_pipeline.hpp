#pragma once

#include <memory>
#include <vector>

#include "auto_aim_capstone/simple_ekf.hpp"
#include "auto_aim_capstone/types.hpp"

namespace rm_capstone {

/// RM2027 端到端自瞄核心流水线
/// 学生需在 src/auto_aim_pipeline.cpp 中依次补全 Task 01 ~ Task 05：
///   Task 01: detectArmors()         — 传统视觉灯条提取与装甲板配对 (Lecture 4.2)
///   Task 02: solveArmorPnP()        — 单块装甲板 solvePnP 3D 位姿解算 (Lecture 4.4 / HW4)
///   Task 03: transformToWorld()     — 相机系 -> 云台系 -> 世界系 SE(3) 坐标变换 (Lecture 3 / HW3)
///   Task 04: updateWholeVehicleEKF()— 13 维整车 EKF 追踪与小陀螺状态估计 (Lecture 5 / HW5)
///   Task 05: computeAimCommand()    — 重力+空气阻力弹道迭代解算、延迟/飞行时间预测、选板与火控决策
class AutoAimPipeline {
public:
    explicit AutoAimPipeline(const SimConfig &config);

    /// 重置内部状态（切换场景时调用）
    void reset();

    /// 完整端到端单帧处理入口（已由框架串联好，学生无需修改）
    AimCommand processFrame(const cv::Mat &image_bgr,
                            const GimbalState &gimbal,
                            std::vector<ArmorDetection> *out_detections = nullptr,
                            std::vector<ArmorObsWorld> *out_world_obs = nullptr);

    /// 调试模式入口（--mode tracker_only）：跳过检测与 PnP，直接将世界系观测送入 EKF 与火控
    AimCommand processWorldObservations(const std::vector<ArmorObsWorld> &world_obs,
                                        const GimbalState &gimbal);

    /// 获取当前 13 维整车估计状态（供评测与 HUD 显示）
    const RobotState13D &currentEstimate() const { return robot_state_; }

    // ==================== 以下 5 个核心模块由学生实现 ====================

    /// Task 01: 从 BGR 相机图像中检测敌方颜色的装甲板，输出 4 个有序角点（左上/右上/右下/左下）
    std::vector<ArmorDetection> detectArmors(const cv::Mat &image_bgr) const;

    /// Task 02: 利用 4 个有序像素角点与相机内参，调用 cv::solvePnP 求解相机系 3D 位姿
    ArmorPoseCam solveArmorPnP(const ArmorDetection &det) const;

    /// Task 03: 将相机系装甲板位姿变换到世界系（FLU），输出世界系 3D 位置与 armor_yaw
    ArmorObsWorld transformToWorld(const ArmorPoseCam &pose_cam, const GimbalState &gimbal) const;

    /// Task 04: 用本帧世界系观测更新 13 维整车 EKF（含最小角度差 ID 匹配、角度解缠、单/双板噪声切换与发散保护）
    void updateWholeVehicleEKF(const std::vector<ArmorObsWorld> &obs_list, double timestamp);

    /// Task 05: 基于整车估计状态与当前云台状态，完成：
    ///   1) 迭代求解重力 + 空气阻力弹道（飞行时间 t_fly、目标 yaw/pitch）；
    ///   2) 结合系统延迟 t_latency + t_fly 预测未来整车与 4 块装甲板位置；
    ///   3) 最优装甲板选择（或高速小陀螺中心/最佳受击窗口选择）；
    ///   4) 火控开火门控判定（收敛性、云台跟踪误差、装甲板朝向角）。
    AimCommand computeAimCommand(const GimbalState &gimbal);

private:
    using StateVec = SimpleEKF<13, 4>::StateVector;
    using StateMat = SimpleEKF<13, 4>::StateMatrix;
    using MeasVec = SimpleEKF<13, 4>::MeasurementVector;
    using MeasMat = SimpleEKF<13, 4>::MeasurementMatrix;

    static StateVec transitionFunction(const StateVec &x, double dt);
    static StateMat transitionJacobian(const StateVec &x, double dt);
    static SimpleEKF<13, 4>::MeasurementFunction makeMeasurementFunction(int armor_id);

    void initTracker(const ArmorObsWorld &first_obs, double timestamp);

    /// 辅助函数：给定目标 3D 位置（相对枪口），迭代求解含空气阻力与重力的弹道仰角与飞行时间
    bool solveBallisticPitch(double horiz_dist,
                             double delta_z,
                             double &out_pitch,
                             double &out_tof) const;

    SimConfig cfg_;
    SimpleEKF<13, 4> ekf_;
    EKFConfig<13, 4> single_armor_cfg_;
    EKFConfig<13, 4> double_armor_cfg_;

    RobotState13D robot_state_;
    double last_update_time_ = -1.0;
    double last_obs_time_ = -1.0;
    int last_selected_armor_id_ = -1;
};

}  // namespace rm_capstone
