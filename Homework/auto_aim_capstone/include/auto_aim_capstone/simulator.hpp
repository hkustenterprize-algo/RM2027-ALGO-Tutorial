#pragma once

#include <random>
#include <string>
#include <vector>

#include "auto_aim_capstone/types.hpp"

namespace rm_capstone {

enum class ScenarioId {
    PATROL = 1,          // 场景 1：匀速平移巡逻（无自旋）
    SPIN_SLOW = 2,       // 场景 2：中速小陀螺 + 缓步漂移
    SPIN_FAST_MOVE = 3,  // 场景 3：高速小陀螺 + 蛇皮走位 + 背景干扰
    COMPOSITE = 4        // 场景 4：综合压力测试（变速变向 + 远距 + 遮挡丢帧）
};

struct BulletState {
    Eigen::Vector3d pos = Eigen::Vector3d::Zero();
    Eigen::Vector3d vel = Eigen::Vector3d::Zero();
    double spawn_time = 0.0;
    bool active = true;
};

struct HitEvent {
    double time = 0.0;
    int armor_id = -1;
    Eigen::Vector3d world_pos = Eigen::Vector3d::Zero();
};

/// 轻量级 RM2027 闭环自瞄仿真器（OpenCV + Eigen，零重型依赖）
class ClosedLoopSimulator {
public:
    ClosedLoopSimulator(const SimConfig &config, ScenarioId scenario, uint32_t seed = 2027);

    double duration() const { return duration_s_; }
    std::string scenarioName() const;

    /// 获取当前视觉帧（含 OpenCV 渲染相机图像、云台状态、调试用带噪观测及评测真值）
    SimFrame captureFrame();

    /// 应用学生自瞄指令，推进物理仿真一个视觉帧周期（内部以 1000Hz 子步进更新云台、敌人与飞行弹丸）
    void step(const AimCommand &cmd);

    /// 绘制实时调试 HUD（左侧：相机画面 + 检测框 + 瞄准准星；右侧：俯视 2D 战术雷达图）
    cv::Mat renderHud(const SimFrame &frame,
                      const std::vector<ArmorDetection> &detections,
                      const RobotState13D &est_state,
                      const AimCommand &cmd) const;

    int shotsFired() const { return shots_fired_; }
    int hits() const { return hits_; }
    const std::vector<HitEvent> &recentHits() const { return hit_events_; }

private:
    struct ArmorWorldGeom {
        int id = 0;
        Eigen::Vector3d center = Eigen::Vector3d::Zero();
        Eigen::Matrix3d r_world_armor = Eigen::Matrix3d::Identity();
        Eigen::Vector3d outward_normal = Eigen::Vector3d::Zero();
        double armor_yaw = 0.0;
    };

    void updateEnemyGroundTruth(double t);
    std::vector<ArmorWorldGeom> computeEnemyArmors(const RobotState13D &state) const;
    cv::Mat renderCameraImage(const std::vector<ArmorWorldGeom> &armors, bool occluded);
    void spawnBullet();
    void stepBullets(double dt);
    bool checkBulletHit(const Eigen::Vector3d &p0,
                        const Eigen::Vector3d &p1,
                        const std::vector<ArmorWorldGeom> &armors,
                        int &hit_armor_id,
                        Eigen::Vector3d &hit_pos) const;

    SimConfig cfg_;
    ScenarioId scenario_;
    double duration_s_ = 12.0;
    double sim_time_ = 0.0;

    GimbalState gimbal_;
    RobotState13D enemy_gt_;
    bool occluded_ = false;

    double last_fire_time_ = -10.0;
    int shots_fired_ = 0;
    int hits_ = 0;
    std::vector<BulletState> bullets_;
    std::vector<HitEvent> hit_events_;

    std::mt19937 rng_;
};

}  // namespace rm_capstone
