// RM2027 自瞄大作业 3（aim_hw3）学生作业模板：
// 请依次补全下方 Task 01 ~ Task 05，在 RViz 2 中跑通非同轴偏置弹道 + 动目标迭代 + 对称窗 MPC + 三重火控，
// 15s 自动验收满足：发射数 >= 20 且 命中率 >= 75%（终端打印 [PASS]）。

#include <Eigen/Dense>
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <limits>
#include <memory>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/LinearMath/Transform.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <vector>
#include <visualization_msgs/msg/marker_array.hpp>

#include "aim_common.hpp"
#include "tinympc/tiny_api.hpp"

using namespace std::chrono_literals;
using namespace aim_hw3;

namespace {

struct RobotState {
    double stamp = 0.0;
    Eigen::Vector3d center = Eigen::Vector3d::Zero();
    Eigen::Vector3d vel = Eigen::Vector3d::Zero();
    double yaw = 0.0;
    double vyaw = 0.0;
    double r1 = 0.26;
    double r2 = 0.21;
    std::array<double, 4> heights{0.0, 0.04, 0.0, 0.04};
    bool valid = false;
};

struct ArmorPoint {
    int id = 0;
    Eigen::Vector3d pos = Eigen::Vector3d::Zero();
    double armor_yaw = 0.0;
};

struct AimResult {
    bool valid = false;
    int armor_id = -1;
    double yaw = 0.0;
    double pitch = 0.0;
    double t_fly = 0.0;
    double armor_yaw = 0.0;
    Eigen::Vector3d hit_pos = Eigen::Vector3d::Zero();
    Eigen::Vector3d muzzle_pos = Eigen::Vector3d::Zero();
};

ArmorPoint predictArmor(const RobotState &st, double dt, int id) {
    const Eigen::Vector3d c = st.center + st.vel * dt;
    const double r_id = (id % 2 == 0) ? st.r1 : st.r2;
    const double a_yaw = normalizeAngle(st.yaw + st.vyaw * dt + id * 0.5 * M_PI);
    ArmorPoint ap;
    ap.id = id;
    ap.armor_yaw = a_yaw;
    ap.pos = {c.x() - r_id * std::cos(a_yaw),
              c.y() - r_id * std::sin(a_yaw),
              c.z() + st.heights[id]};
    return ap;
}

}  // namespace

class AimCommanderNode : public rclcpp::Node {
public:
    AimCommanderNode()
        : Node("aim_commander_node"),
          tf_buffer_(get_clock()),
          tf_listener_(tf_buffer_) {
        yaw_solver_ = createTinyMpcSolver();
        pitch_solver_ = createTinyMpcSolver();
        state_sub_ = create_subscription<std_msgs::msg::Float64MultiArray>(
            "/sim/robot_state", 10,
            std::bind(&AimCommanderNode::onRobotState, this, std::placeholders::_1));
        joint_sub_ = create_subscription<sensor_msgs::msg::JointState>(
            "/joint_states", 10,
            std::bind(&AimCommanderNode::onJointState, this, std::placeholders::_1));

        cmd_pub_ = create_publisher<std_msgs::msg::Float64MultiArray>("/gimbal/cmd", 10);
        plan_marker_pub_ = create_publisher<visualization_msgs::msg::MarkerArray>("/aim_hw3/plan_markers", 10);

        timer_ = create_wall_timer(20ms, std::bind(&AimCommanderNode::onTimer, this));
        RCLCPP_INFO(get_logger(), "AimCommanderNode (Student Template) started. Complete Task 01 ~ 05!");
    }

private:
    static TinySolver *createTinyMpcSolver() {
        Eigen::MatrixXd A(2, 2);
        A << 1.0, kMpcDt,
             0.0, 1.0;
        Eigen::MatrixXd B(2, 1);
        B << 0.5 * kMpcDt * kMpcDt,
             kMpcDt;
        Eigen::VectorXd f = Eigen::VectorXd::Zero(2);
        Eigen::Vector2d Q_vec(2.0e6, 0.0);
        Eigen::Matrix<double, 1, 1> R_vec(1.0);

        TinySolver *solver = nullptr;
        tiny_setup(&solver, A, B, f, Q_vec.asDiagonal(), R_vec.asDiagonal(),
                   1.0, 2, 1, kMpcHorizon, 0);
        Eigen::MatrixXd x_min = Eigen::MatrixXd::Constant(2, kMpcHorizon, -1e17);
        Eigen::MatrixXd x_max = Eigen::MatrixXd::Constant(2, kMpcHorizon, 1e17);
        Eigen::MatrixXd u_min = Eigen::MatrixXd::Constant(1, kMpcHorizon - 1, -kMaxGimbalAcc);
        Eigen::MatrixXd u_max = Eigen::MatrixXd::Constant(1, kMpcHorizon - 1, kMaxGimbalAcc);
        tiny_set_bound_constraints(solver, x_min, x_max, u_min, u_max);
        solver->settings->max_iter = 20;
        return solver;
    }

    bool initStaticTransforms() {
        if (tf_ready_) return true;
        try {
            auto t1 = tf_buffer_.lookupTransform("gimbal_odom", "gimbal_yaw_link", tf2::TimePointZero);
            auto t2 = tf_buffer_.lookupTransform("gimbal_yaw_link", "gimbal_pitch_link", tf2::TimePointZero);
            auto t3 = tf_buffer_.lookupTransform("gimbal_pitch_link", "barrel_link", tf2::TimePointZero);
            tf2::fromMsg(t1.transform, T_odom_yaw_);
            tf2::fromMsg(t2.transform, T_yaw_pitch_);
            tf2::fromMsg(t3.transform, T_pitch_barrel_);
            tf_ready_ = true;
            return true;
        } catch (const tf2::TransformException &) {
            return false;
        }
    }

    // 给定假定 (yaw, pitch)，使用预读取的静态 TF 链计算非同轴枪口在 gimbal_odom 中的世界坐标
    Eigen::Vector3d computeMuzzleFK(double yaw, double pitch) const {
        const double cy = std::cos(yaw), sy = std::sin(yaw);
        tf2::Matrix3x3 R_yaw(cy, -sy, 0, sy, cy, 0, 0, 0, 1);
        tf2::Transform T_oy(R_yaw, T_odom_yaw_.getOrigin());

        const double cp = std::cos(-pitch), sp = std::sin(-pitch);
        tf2::Matrix3x3 R_pitch(cp, 0, sp, 0, 1, 0, -sp, 0, cp);
        tf2::Transform T_yp(R_pitch, T_yaw_pitch_.getOrigin());

        const tf2::Transform T_ob = T_oy * T_yp * T_pitch_barrel_;
        const tf2::Vector3 m = T_ob.getOrigin();
        return {m.x(), m.y(), m.z()};
    }

    // ==================== Task 01 ====================
    // 补全非同轴枪管偏置 FK + 17mm 空气阻力内迭代：
    //   外层循环（约 8 次）：
    //     1. 调用 computeMuzzleFK(yaw, pitch) 求枪口位置 muzzle
    //     2. rel = ap.pos - muzzle，更新 yaw_new = atan2(rel.y(), rel.x())，d = rel.head<2>().norm()，h = rel.z()
    //     3. 内层循环（17mm 空气阻力逐次高度补偿）：
    //          t_new = (exp(kDragCoeff17mm * d) - 1) / (kDragCoeff17mm * kBulletSpeed * cos(pitch_new))
    //          z_hit = kBulletSpeed * sin(pitch_new) * t_new - 0.5 * kGravity * t_new^2
    //          h_aim += (h - z_hit)
    //     4. 角度变化 < 1e-6 时提前收敛
    AimResult solveTargetPointOffset(const ArmorPoint &ap) const {
        AimResult res;
        res.armor_id = ap.id;
        res.armor_yaw = ap.armor_yaw;
        res.hit_pos = ap.pos;
        // TODO: 替换为非同轴 FK + 17mm 风阻嵌套迭代
        res.yaw = std::atan2(ap.pos.y(), ap.pos.x());
        res.pitch = std::atan2(ap.pos.z(), ap.pos.head<2>().norm());
        res.t_fly = ap.pos.head<2>().norm() / kBulletSpeed;
        res.muzzle_pos = Eigen::Vector3d::Zero();
        res.valid = true;
        return res;
    }

    // ==================== Task 02 ====================
    // 补全动目标提前量外迭代：
    //   先在时刻 delay 求解初值 t_fly，随后循环最多 10 次：
    //     predictArmor(st, delay + t_fly, id) -> solveTargetPointOffset(...)
    //     直到 |next.t_fly - t_fly| < 1e-6
    AimResult solveMovingLead(const RobotState &st, double delay, int id) const {
        // TODO: 补全 delay + t_fly 动目标外迭代
        return solveTargetPointOffset(predictArmor(st, delay, id));
    }

    // ==================== Task 03 ====================
    // 补全多装甲板选板策略：
    //   1. 遍历 id = 0..3 调用 solveMovingLead(st, delay, id)
    //   2. 计算每块板夹角差 diff = normalizeAngle(c.armor_yaw - c.yaw)：
    //      - 直瞄候选：min |diff|
    //      - 提前等待候选：离下一次入窗边界 start_pos = (st.vyaw > 0 ? -shoot_range_ : shoot_range_) 最近
    //   3. 当 min_direct <= shoot_range_ * 1.05 选直瞄，否则选提前等待，并结合 sticky_id 加迟滞防抖
    AimResult selectTargetArmor(const RobotState &st, double delay, int *sticky_id = nullptr) const {
        (void)sticky_id;
        // TODO: 补全选板与迟滞防抖逻辑
        return solveMovingLead(st, delay, 0);
    }

    // ==================== Task 04 ====================
    // 补全对称时间窗 TinyMPC 云台轨迹规划：
    //   1. 在 center_delay + (i - 1 - kMpcHalfHorizon) * kMpcDt 处采样 kMpcHorizon + 2 个参考 (yaw, pitch)
    //   2. 以中心点 base.yaw 为基准构造相对 yaw 与中心差分角速度矩阵 yaw_ref / pitch_ref (2 x kMpcHorizon)
    //   3. 对 yaw_solver_ / pitch_solver_ 依次调用：
    //        tiny_set_x0(solver, ref.col(0));
    //        solver->work->Xref = ref;
    //        tiny_solve(solver);
    //      提取中点 kMpcHalfHorizon 的 (angle, vel, acc) 三量前馈（yaw 需加回 base.yaw）
    bool planGimbalMpc(const RobotState &st, double center_delay,
                       AxisPlan &yaw_plan, AxisPlan &pitch_plan) {
        const AimResult base = selectTargetArmor(st, center_delay, nullptr);
        if (!base.valid) return false;
        // TODO: 补全对称窗采样与 TinyMPC 求解
        yaw_plan = {base.yaw, 0.0, 0.0};
        pitch_plan = {base.pitch, 0.0, 0.0};
        return true;
    }

    // ==================== Task 05 ====================
    // 补全三重火控门控（同时通过才返回 true）：
    //   Gate 1（切板过渡关）：hypot(plan_shoot.yaw - ref_shoot.yaw, plan_shoot.pitch - ref_shoot.pitch) <= fire_thresh_
    //   Gate 2（云台到位关）：hypot(cur_gimbal_yaw_ - ideal_now.yaw, cur_gimbal_pitch_ - ideal_now.pitch) <= aim_thresh_
    //   Gate 3（装甲板朝向关）：|normalizeAngle(ref_shoot.armor_yaw - ref_shoot.yaw)| <= shoot_range_
    bool checkFireControl(const AxisPlan &yaw_plan_shoot,
                          const AxisPlan &pitch_plan_shoot,
                          const AimResult &ref_shoot,
                          const AimResult &ideal_now) const {
        (void)yaw_plan_shoot;
        (void)pitch_plan_shoot;
        (void)ref_shoot;
        (void)ideal_now;
        // TODO: 补全三重火控门控
        return false;
    }

    void onRobotState(const std_msgs::msg::Float64MultiArray::SharedPtr msg) {
        if (msg->data.size() < 14) return;
        robot_state_.stamp = msg->data[0];
        robot_state_.center = {msg->data[1], msg->data[2], msg->data[3]};
        robot_state_.vel = {msg->data[4], msg->data[5], msg->data[6]};
        robot_state_.yaw = msg->data[7];
        robot_state_.vyaw = msg->data[8];
        robot_state_.r1 = msg->data[9];
        robot_state_.r2 = msg->data[10];
        robot_state_.heights = {0.0, msg->data[11], msg->data[12], msg->data[13]};
        robot_state_.valid = true;
    }

    void onJointState(const sensor_msgs::msg::JointState::SharedPtr msg) {
        if (msg->position.size() < 2) return;
        cur_gimbal_yaw_ = msg->position[0];
        cur_gimbal_pitch_ = -msg->position[1];
        joint_ready_ = true;
    }

    void onTimer() {
        if (!robot_state_.valid || !initStaticTransforms()) return;

        const AimResult ideal_now = selectTargetArmor(robot_state_, 0.0, &last_armor_id_);
        const AimResult ref_shoot = selectTargetArmor(robot_state_, kShootDelay, nullptr);

        AxisPlan yaw_ctrl, pitch_ctrl, yaw_shoot, pitch_shoot;
        if (!planGimbalMpc(robot_state_, kControlDelay, yaw_ctrl, pitch_ctrl)) return;
        if (!planGimbalMpc(robot_state_, kShootDelay, yaw_shoot, pitch_shoot)) return;

        const bool fire = checkFireControl(yaw_shoot, pitch_shoot, ref_shoot, ideal_now);

        std_msgs::msg::Float64MultiArray cmd;
        cmd.data = {yaw_ctrl.angle, pitch_ctrl.angle,
                    yaw_ctrl.vel, pitch_ctrl.vel,
                    yaw_ctrl.acc, pitch_ctrl.acc,
                    fire ? 1.0 : 0.0};
        cmd_pub_->publish(cmd);

        publishPlanMarkers(ref_shoot, fire);
    }

    void publishPlanMarkers(const AimResult &aim, bool fire) {
        if (!aim.valid) return;
        visualization_msgs::msg::MarkerArray arr;
        const auto stamp = now();

        visualization_msgs::msg::Marker pt;
        pt.header.stamp = stamp;
        pt.header.frame_id = "gimbal_odom";
        pt.ns = "predicted_hit";
        pt.id = 0;
        pt.type = visualization_msgs::msg::Marker::SPHERE;
        pt.action = visualization_msgs::msg::Marker::ADD;
        pt.pose.position.x = aim.hit_pos.x();
        pt.pose.position.y = aim.hit_pos.y();
        pt.pose.position.z = aim.hit_pos.z();
        pt.scale.x = pt.scale.y = pt.scale.z = 0.09;
        pt.color.r = fire ? 0.1f : 1.0f;
        pt.color.g = fire ? 1.0f : 0.72f;
        pt.color.b = fire ? 0.35f : 0.1f;
        pt.color.a = 0.85f;
        arr.markers.push_back(pt);

        visualization_msgs::msg::Marker arc;
        arc.header.stamp = stamp;
        arc.header.frame_id = "gimbal_odom";
        arc.ns = "ballistic_arc";
        arc.id = 0;
        arc.type = visualization_msgs::msg::Marker::LINE_STRIP;
        arc.action = visualization_msgs::msg::Marker::ADD;
        arc.scale.x = 0.015;
        arc.color.r = fire ? 0.2f : 0.4f;
        arc.color.g = fire ? 1.0f : 0.8f;
        arc.color.b = fire ? 0.4f : 1.0f;
        arc.color.a = 0.8f;
        const double vx0 = kBulletSpeed * std::cos(aim.pitch);
        const double vz0 = kBulletSpeed * std::sin(aim.pitch);
        for (int i = 0; i <= 25; ++i) {
            const double t = aim.t_fly * static_cast<double>(i) / 25.0;
            const double d = std::log(1.0 + kDragCoeff17mm * vx0 * t) / kDragCoeff17mm;
            const double z = vz0 * t - 0.5 * kGravity * t * t;
            geometry_msgs::msg::Point p;
            p.x = aim.muzzle_pos.x() + d * std::cos(aim.yaw);
            p.y = aim.muzzle_pos.y() + d * std::sin(aim.yaw);
            p.z = aim.muzzle_pos.z() + z;
            arc.points.push_back(p);
        }
        arr.markers.push_back(arc);
        plan_marker_pub_->publish(arr);
    }

    const double shoot_range_ = 0.55;
    const double switch_hysteresis_ = 0.05;
    const double fire_thresh_ = 0.035;
    const double aim_thresh_ = 0.045;

    tf2_ros::Buffer tf_buffer_;
    tf2_ros::TransformListener tf_listener_;
    tf2::Transform T_odom_yaw_, T_yaw_pitch_, T_pitch_barrel_;
    bool tf_ready_ = false;

    TinySolver *yaw_solver_ = nullptr;
    TinySolver *pitch_solver_ = nullptr;

    RobotState robot_state_;
    double cur_gimbal_yaw_ = 0.0;
    double cur_gimbal_pitch_ = 0.0;
    bool joint_ready_ = false;
    int last_armor_id_ = -1;

    rclcpp::Subscription<std_msgs::msg::Float64MultiArray>::SharedPtr state_sub_;
    rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_sub_;
    rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr cmd_pub_;
    rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr plan_marker_pub_;
    rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char **argv) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<AimCommanderNode>());
    rclcpp::shutdown();
    return 0;
}
