// RM2027 自瞄大作业 2（aim_hw2）：30Hz 虚拟相机 + 小陀螺 AprilTag 靶车仿真节点
// 发布：
//   - /joint_states        (驱动 robot_state_publisher 发布云台动态 TF 树)
//   - /camera/image_raw    (1280x720 bgr8 虚拟相机画面，含小陀螺底盘与最正对 AprilTag 36h11 装甲板)
//   - /sim/gt_state        (车体真值状态，供自动验收脚本评估 RMSE / vyaw / r1 / r2)
//   - /aim_hw2/gt_markers  (半透明灰色真值参考 Marker，供 RViz 2 对照)

#include <Eigen/Dense>
#include <Eigen/Geometry>
#include <array>
#include <chrono>
#include <cmath>
#include <cstring>
#include <geometry_msgs/msg/pose_array.hpp>
#include <limits>
#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>
#include <opencv2/objdetect/aruco_detector.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <vector>
#include <visualization_msgs/msg/marker_array.hpp>

#include "simple_ekf.hpp"

using namespace std::chrono_literals;

namespace {

constexpr int kImgWidth = 1280;
constexpr int kImgHeight = 720;
constexpr double kFx = 900.0;
constexpr double kFy = 900.0;
constexpr double kCx = 640.0;
constexpr double kCy = 360.0;
constexpr double kTagSize = 0.16;  // AprilTag 黑色外框真实物理边长 (m)

constexpr int kTagCorePx = 200;
constexpr int kTagPadPx = 50;  // 25% 白色 Quiet Zone 留白，保证 ArucoDetector 100% 稳定检出
constexpr int kTagTexPx = kTagCorePx + 2 * kTagPadPx;

bool projectToPixel(const Eigen::Vector3d &p_opt, cv::Point2f &uv) {
    if (p_opt.z() <= 0.15) return false;
    uv.x = static_cast<float>(kFx * p_opt.x() / p_opt.z() + kCx);
    uv.y = static_cast<float>(kFy * p_opt.y() / p_opt.z() + kCy);
    return true;
}

sensor_msgs::msg::Image matToImageMsg(const cv::Mat &bgr,
                                      const rclcpp::Time &stamp,
                                      const std::string &frame_id) {
    sensor_msgs::msg::Image msg;
    msg.header.stamp = stamp;
    msg.header.frame_id = frame_id;
    msg.height = static_cast<uint32_t>(bgr.rows);
    msg.width = static_cast<uint32_t>(bgr.cols);
    msg.encoding = "bgr8";
    msg.is_bigendian = 0;
    msg.step = static_cast<uint32_t>(bgr.cols * 3);
    msg.data.resize(static_cast<size_t>(msg.step) * msg.height);
    if (bgr.isContinuous()) {
        std::memcpy(msg.data.data(), bgr.data, msg.data.size());
    } else {
        for (int r = 0; r < bgr.rows; ++r) {
            std::memcpy(msg.data.data() + static_cast<size_t>(r) * msg.step, bgr.ptr(r), msg.step);
        }
    }
    return msg;
}

}  // namespace

class SimPublisherNode : public rclcpp::Node {
public:
    SimPublisherNode() : Node("sim_publisher_node") {
        // 预生成 ID 0~3 四张带 25% 白色 Quiet Zone 的 AprilTag 36h11 纹理图
        const auto dict = cv::aruco::getPredefinedDictionary(cv::aruco::DICT_APRILTAG_36h11);
        for (int id = 0; id < 4; ++id) {
            cv::Mat raw;
            cv::aruco::generateImageMarker(dict, id, kTagCorePx, raw, 1);
            cv::Mat padded(kTagTexPx, kTagTexPx, CV_8UC1, cv::Scalar(246));
            cv::Mat roi = padded(cv::Rect(kTagPadPx, kTagPadPx, kTagCorePx, kTagCorePx));
            for (int r = 0; r < kTagCorePx; ++r) {
                for (int c = 0; c < kTagCorePx; ++c) {
                    roi.at<uint8_t>(r, c) = (raw.at<uint8_t>(r, c) > 127) ? 246 : 16;
                }
            }
            cv::cvtColor(padded, tag_textures_[id], cv::COLOR_GRAY2BGR);
        }

        // 纹理中黑色外框 4 角精确对应真实物理尺寸 TAG_SIZE = 0.16 m
        src_inner_pts_ = {
            cv::Point2f(kTagPadPx - 0.5f, kTagPadPx - 0.5f),
            cv::Point2f(kTagPadPx + kTagCorePx - 0.5f, kTagPadPx - 0.5f),
            cv::Point2f(kTagPadPx + kTagCorePx - 0.5f, kTagPadPx + kTagCorePx - 0.5f),
            cv::Point2f(kTagPadPx - 0.5f, kTagPadPx + kTagCorePx - 0.5f),
        };

        joint_pub_ = create_publisher<sensor_msgs::msg::JointState>("/joint_states", 10);
        image_pub_ = create_publisher<sensor_msgs::msg::Image>("/camera/image_raw", rclcpp::QoS(1));
        gt_state_pub_ = create_publisher<geometry_msgs::msg::PoseArray>("/sim/gt_state", 10);
        gt_marker_pub_ = create_publisher<visualization_msgs::msg::MarkerArray>("/aim_hw2/gt_markers", 10);

        timer_ = create_wall_timer(33ms, std::bind(&SimPublisherNode::onTimer, this));  // 30 Hz
        RCLCPP_INFO(get_logger(),
                    "SimPublisherNode started (30 Hz): publishing /joint_states, /camera/image_raw (1280x720 AprilTag), "
                    "/sim/gt_state, /aim_hw2/gt_markers");
    }

private:
    void onTimer() {
        const auto stamp = now();
        const double t = sim_time_;
        sim_time_ += dt_;

        // 1. 小陀螺靶车运动学：前 7 秒匀速巡航，随后往返巡航；保持 AprilTag 在画面中约 56~69 px
        const double patrol_half_period = 7.0;
        const double phase = std::fmod(t, 2.0 * patrol_half_period);
        double cx = 0.0, cy = 0.0, vx = 0.0, vy = 0.0;
        if (phase < patrol_half_period) {
            vx = base_vx_;
            vy = base_vy_;
            cx = init_cx_ + vx * phase;
            cy = init_cy_ + vy * phase;
        } else {
            const double back_t = phase - patrol_half_period;
            vx = -base_vx_;
            vy = -base_vy_;
            cx = (init_cx_ + base_vx_ * patrol_half_period) + vx * back_t;
            cy = (init_cy_ + base_vy_ * patrol_half_period) + vy * back_t;
        }
        const double cz = init_cz_;
        const double center_yaw = rm_tuto::normalizeAngle(true_vyaw_ * t);

        // 2. 动态云台 Yaw/Pitch 跟踪靶车中心（带平滑小幅摆动，保证靶车始终位于视野中央）
        const double gimbal_yaw = std::atan2(cy, cx) + 0.04 * std::sin(1.8 * t);
        const double horiz_dist = std::hypot(cx, cy);
        const double gimbal_pitch = -std::atan2(cz - 0.37, horiz_dist) + 0.025 * std::cos(2.2 * t);

        sensor_msgs::msg::JointState js;
        js.header.stamp = stamp;
        js.name = {"gimbal_yaw_joint", "gimbal_pitch_joint"};
        js.position = {gimbal_yaw, gimbal_pitch};
        joint_pub_->publish(js);

        // 3. 精确前向运动学 FK：gimbal_odom -> camera_optical_frame（与 urdf/gimbal.urdf 严格一致）
        Eigen::Isometry3d T_odom_yaw = Eigen::Isometry3d::Identity();
        T_odom_yaw.translate(Eigen::Vector3d(0.0, 0.0, 0.25));
        T_odom_yaw.rotate(Eigen::AngleAxisd(gimbal_yaw, Eigen::Vector3d::UnitZ()));

        Eigen::Isometry3d T_yaw_pitch = Eigen::Isometry3d::Identity();
        T_yaw_pitch.translate(Eigen::Vector3d(0.0, 0.0, 0.12));
        T_yaw_pitch.rotate(Eigen::AngleAxisd(gimbal_pitch, Eigen::Vector3d::UnitY()));

        Eigen::Isometry3d T_pitch_cam = Eigen::Isometry3d::Identity();
        T_pitch_cam.translate(Eigen::Vector3d(0.12, 0.0, 0.06));

        Eigen::Isometry3d T_cam_opt = Eigen::Isometry3d::Identity();
        T_cam_opt.rotate(Eigen::AngleAxisd(-M_PI / 2.0, Eigen::Vector3d::UnitZ()) *
                         Eigen::AngleAxisd(-M_PI / 2.0, Eigen::Vector3d::UnitX()));

        const Eigen::Isometry3d T_odom_opt = T_odom_yaw * T_yaw_pitch * T_pitch_cam * T_cam_opt;
        const Eigen::Isometry3d T_opt_odom = T_odom_opt.inverse();

        // 4. 选出当前最正对相机的 1 块装甲板并渲染虚拟相机图像 /camera/image_raw
        const double camera_to_center_yaw = std::atan2(cy, cx);
        int best_id = 0;
        double min_facing_err = std::numeric_limits<double>::max();
        for (int id = 0; id < 4; ++id) {
            const double armor_yaw = rm_tuto::normalizeAngle(center_yaw + id * M_PI / 2.0);
            const double facing_err = std::abs(rm_tuto::normalizeAngle(armor_yaw - camera_to_center_yaw));
            if (facing_err < min_facing_err) {
                min_facing_err = facing_err;
                best_id = id;
            }
        }

        cv::Mat frame = renderCameraFrame(T_opt_odom, cx, cy, cz, center_yaw, best_id);
        image_pub_->publish(matToImageMsg(frame, stamp, "camera_optical_frame"));

        // 5. 发布车体真值状态（标准 PoseArray，无自定义 msg）
        geometry_msgs::msg::PoseArray gt_msg;
        gt_msg.header.stamp = stamp;
        gt_msg.header.frame_id = "gimbal_odom";

        geometry_msgs::msg::Pose p0, p1, p2;
        p0.position.x = cx;
        p0.position.y = cy;
        p0.position.z = cz;
        Eigen::Quaterniond q_yaw(Eigen::AngleAxisd(center_yaw, Eigen::Vector3d::UnitZ()));
        p0.orientation.x = q_yaw.x();
        p0.orientation.y = q_yaw.y();
        p0.orientation.z = q_yaw.z();
        p0.orientation.w = q_yaw.w();

        p1.position.x = vx;
        p1.position.y = vy;
        p1.position.z = 0.0;
        p1.orientation.w = 1.0;

        p2.position.x = true_vyaw_;
        p2.position.y = true_r1_;
        p2.position.z = true_r2_;
        p2.orientation.w = 1.0;

        gt_msg.poses = {p0, p1, p2};
        gt_state_pub_->publish(gt_msg);

        // 6. 发布半透明灰色真值参考 Marker（供 RViz 2 对照）
        publishGtMarkers(stamp, cx, cy, cz, center_yaw);
    }

    cv::Mat renderCameraFrame(const Eigen::Isometry3d &T_opt_odom,
                              double cx, double cy, double cz, double center_yaw, int best_id) const {
        // 深灰仿真赛场背景（带纵向渐变）
        cv::Mat img(kImgHeight, kImgWidth, CV_8UC3, cv::Scalar(34, 38, 46));
        for (int r = 0; r < kImgHeight; ++r) {
            const double alpha = static_cast<double>(r) / kImgHeight;
            const uint8_t b = static_cast<uint8_t>(26 + 18 * alpha);
            const uint8_t g = static_cast<uint8_t>(30 + 18 * alpha);
            const uint8_t rr = static_cast<uint8_t>(36 + 20 * alpha);
            img.row(r).setTo(cv::Scalar(b, g, rr));
        }

        // 4.1 绘制赛场地面透视网格 (z = 0)
        const cv::Scalar grid_color(58, 66, 78);
        for (double gx = 0.5; gx <= 5.5; gx += 0.5) {
            cv::Point2f p0, p1;
            if (projectToPixel(T_opt_odom * Eigen::Vector3d(gx, -2.5, 0.0), p0) &&
                projectToPixel(T_opt_odom * Eigen::Vector3d(gx, 2.5, 0.0), p1)) {
                cv::line(img, p0, p1, grid_color, 1, cv::LINE_AA);
            }
        }
        for (double gy = -2.5; gy <= 2.5; gy += 0.5) {
            cv::Point2f p0, p1;
            if (projectToPixel(T_opt_odom * Eigen::Vector3d(0.5, gy, 0.0), p0) &&
                projectToPixel(T_opt_odom * Eigen::Vector3d(5.5, gy, 0.0), p1)) {
                cv::line(img, p0, p1, grid_color, 1, cv::LINE_AA);
            }
        }

        // 4.2 绘制靶车半透明八边形底盘轮廓（增强小陀螺真实感）
        const int kSegs = 8;
        const double chassis_r = 0.16;
        const double z_bot = cz - 0.16;
        const double z_top = cz + 0.06;
        std::vector<cv::Point> bot_poly, top_poly;
        bot_poly.reserve(kSegs);
        top_poly.reserve(kSegs);
        for (int k = 0; k < kSegs; ++k) {
            const double ang = center_yaw + k * (2.0 * M_PI / kSegs) + M_PI / 8.0;
            const double px = cx + chassis_r * std::cos(ang);
            const double py = cy + chassis_r * std::sin(ang);
            cv::Point2f uv_b, uv_t;
            if (projectToPixel(T_opt_odom * Eigen::Vector3d(px, py, z_bot), uv_b) &&
                projectToPixel(T_opt_odom * Eigen::Vector3d(px, py, z_top), uv_t)) {
                bot_poly.emplace_back(cv::Point(cvRound(uv_b.x), cvRound(uv_b.y)));
                top_poly.emplace_back(cv::Point(cvRound(uv_t.x), cvRound(uv_t.y)));
            }
        }
        if (bot_poly.size() == kSegs && top_poly.size() == kSegs) {
            cv::Mat overlay = img.clone();
            std::vector<cv::Point> hull;
            hull.insert(hull.end(), bot_poly.begin(), bot_poly.end());
            hull.insert(hull.end(), top_poly.begin(), top_poly.end());
            std::vector<cv::Point> convex;
            cv::convexHull(hull, convex);
            cv::fillConvexPoly(overlay, convex, cv::Scalar(48, 56, 68), cv::LINE_AA);
            cv::addWeighted(overlay, 0.55, img, 0.45, 0.0, img);

            const cv::Scalar wire_col(135, 175, 200);
            cv::polylines(img, bot_poly, true, wire_col, 1, cv::LINE_AA);
            cv::polylines(img, top_poly, true, wire_col, 2, cv::LINE_AA);
            for (int k = 0; k < kSegs; ++k) {
                cv::line(img, bot_poly[k], top_poly[k], cv::Scalar(95, 125, 145), 1, cv::LINE_AA);
            }
        }

        // 4.3 绘制其余 3 块侧/背装甲板暗色支架轮廓（不贴标签，确保每帧单标签无歧义）
        for (int id = 0; id < 4; ++id) {
            if (id == best_id) continue;
            const double r_id = (id % 2 == 0) ? true_r1_ : true_r2_;
            const double armor_yaw = rm_tuto::normalizeAngle(center_yaw + id * M_PI / 2.0);
            const Eigen::Vector3d center_odom(cx - r_id * std::cos(armor_yaw),
                                              cy - r_id * std::sin(armor_yaw),
                                              cz + true_heights_[id]);
            const Eigen::Vector3d right_odom(std::sin(armor_yaw), -std::cos(armor_yaw), 0.0);
            const Eigen::Vector3d up_odom(0.0, 0.0, 1.0);
            const double half = kTagSize * 0.5;
            const std::array<Eigen::Vector3d, 4> corners_odom = {
                center_odom - half * right_odom + half * up_odom,
                center_odom + half * right_odom + half * up_odom,
                center_odom + half * right_odom - half * up_odom,
                center_odom - half * right_odom - half * up_odom,
            };
            std::vector<cv::Point> poly;
            bool ok = true;
            for (int k = 0; k < 4; ++k) {
                cv::Point2f uv;
                if (!projectToPixel(T_opt_odom * corners_odom[k], uv)) {
                    ok = false;
                    break;
                }
                poly.emplace_back(cv::Point(cvRound(uv.x), cvRound(uv.y)));
            }
            if (ok) {
                cv::fillConvexPoly(img, poly, cv::Scalar(52, 58, 66), cv::LINE_AA);
                cv::polylines(img, poly, true, cv::Scalar(90, 110, 128), 1, cv::LINE_AA);
            }
        }

        // 4.4 渲染最正对相机的 AprilTag 装甲板（0 TL -> 1 TR -> 2 BR -> 3 BL）
        // 在 gimbal_odom 下：
        //   right_odom = ( sin(armor_yaw), -cos(armor_yaw), 0)（从相机看向右）
        //   up_odom    = ( 0,               0,              1)（向上）
        //   标签法向（SOLVEPNP_IPPE_SQUARE 的 +Z_tag = right x up）朝外指向相机，
        //   其反方向 -Z_tag = (cos(armor_yaw), sin(armor_yaw), 0) 指向车体中心（即 armor_yaw）
        const double r_best = (best_id % 2 == 0) ? true_r1_ : true_r2_;
        const double best_yaw = rm_tuto::normalizeAngle(center_yaw + best_id * M_PI / 2.0);
        const Eigen::Vector3d armor_center(cx - r_best * std::cos(best_yaw),
                                           cy - r_best * std::sin(best_yaw),
                                           cz + true_heights_[best_id]);
        const Eigen::Vector3d right_odom(std::sin(best_yaw), -std::cos(best_yaw), 0.0);
        const Eigen::Vector3d up_odom(0.0, 0.0, 1.0);
        const double half = kTagSize * 0.5;

        const std::array<Eigen::Vector3d, 4> tag_corners_odom = {
            armor_center - half * right_odom + half * up_odom,  // 0: TL
            armor_center + half * right_odom + half * up_odom,  // 1: TR
            armor_center + half * right_odom - half * up_odom,  // 2: BR
            armor_center - half * right_odom - half * up_odom,  // 3: BL
        };

        std::vector<cv::Point2f> dst_pts(4);
        bool all_visible = true;
        for (int k = 0; k < 4; ++k) {
            if (!projectToPixel(T_opt_odom * tag_corners_odom[k], dst_pts[k])) {
                all_visible = false;
                break;
            }
        }
        if (all_visible) {
            cv::Mat H = cv::getPerspectiveTransform(src_inner_pts_, dst_pts);
            cv::warpPerspective(tag_textures_[best_id], img, H, img.size(),
                                cv::INTER_LINEAR, cv::BORDER_TRANSPARENT);
        }

        // 视野四角细微取景框标线（远离画面中心，绝不遮挡 AprilTag）
        const cv::Scalar corner_col(85, 110, 130);
        const int m = 48, len = 28;
        cv::line(img, {m, m}, {m + len, m}, corner_col, 2, cv::LINE_AA);
        cv::line(img, {m, m}, {m, m + len}, corner_col, 2, cv::LINE_AA);
        cv::line(img, {kImgWidth - m, m}, {kImgWidth - m - len, m}, corner_col, 2, cv::LINE_AA);
        cv::line(img, {kImgWidth - m, m}, {kImgWidth - m, m + len}, corner_col, 2, cv::LINE_AA);
        cv::line(img, {m, kImgHeight - m}, {m + len, kImgHeight - m}, corner_col, 2, cv::LINE_AA);
        cv::line(img, {m, kImgHeight - m}, {m, kImgHeight - m - len}, corner_col, 2, cv::LINE_AA);
        cv::line(img, {kImgWidth - m, kImgHeight - m}, {kImgWidth - m - len, kImgHeight - m}, corner_col, 2, cv::LINE_AA);
        cv::line(img, {kImgWidth - m, kImgHeight - m}, {kImgWidth - m, kImgHeight - m - len}, corner_col, 2, cv::LINE_AA);

        return img;
    }

    void publishGtMarkers(const rclcpp::Time &stamp, double cx, double cy, double cz, double center_yaw) {
        visualization_msgs::msg::MarkerArray arr;

        visualization_msgs::msg::Marker body;
        body.header.stamp = stamp;
        body.header.frame_id = "gimbal_odom";
        body.ns = "gt_robot";
        body.id = 0;
        body.type = visualization_msgs::msg::Marker::CYLINDER;
        body.action = visualization_msgs::msg::Marker::ADD;
        body.pose.position.x = cx;
        body.pose.position.y = cy;
        body.pose.position.z = cz - 0.06;
        body.pose.orientation.w = 1.0;
        body.scale.x = 0.34;
        body.scale.y = 0.34;
        body.scale.z = 0.14;
        body.color.r = 0.65f;
        body.color.g = 0.68f;
        body.color.b = 0.72f;
        body.color.a = 0.22f;
        arr.markers.push_back(body);

        for (int id = 0; id < 4; ++id) {
            const double r_id = (id % 2 == 0) ? true_r1_ : true_r2_;
            const double armor_yaw = rm_tuto::normalizeAngle(center_yaw + id * M_PI / 2.0);
            const double ax = cx - r_id * std::cos(armor_yaw);
            const double ay = cy - r_id * std::sin(armor_yaw);
            const double az = cz + true_heights_[id];

            visualization_msgs::msg::Marker plate;
            plate.header.stamp = stamp;
            plate.header.frame_id = "gimbal_odom";
            plate.ns = "gt_robot";
            plate.id = 10 + id;
            plate.type = visualization_msgs::msg::Marker::CUBE;
            plate.action = visualization_msgs::msg::Marker::ADD;
            plate.pose.position.x = ax;
            plate.pose.position.y = ay;
            plate.pose.position.z = az;
            Eigen::Quaterniond q(Eigen::AngleAxisd(armor_yaw, Eigen::Vector3d::UnitZ()));
            plate.pose.orientation.x = q.x();
            plate.pose.orientation.y = q.y();
            plate.pose.orientation.z = q.z();
            plate.pose.orientation.w = q.w();
            plate.scale.x = 0.015;
            plate.scale.y = kTagSize;
            plate.scale.z = kTagSize;
            plate.color.r = 0.75f;
            plate.color.g = 0.78f;
            plate.color.b = 0.82f;
            plate.color.a = 0.25f;
            arr.markers.push_back(plate);
        }

        gt_marker_pub_->publish(arr);
    }

    const double dt_ = 1.0 / 30.0;
    double sim_time_ = 0.0;

    // 靶车运动学真值：初始 (2.05, -0.65, 0.25) m，匀速巡航 + 小陀螺 vyaw = 3.5 rad/s
    const double init_cx_ = 2.05;
    const double init_cy_ = -0.65;
    const double init_cz_ = 0.25;
    const double base_vx_ = 0.05;
    const double base_vy_ = 0.22;
    const double true_vyaw_ = 3.5;
    const double true_r1_ = 0.26;
    const double true_r2_ = 0.20;
    const std::array<double, 4> true_heights_ = {0.0, 0.04, 0.0, 0.04};

    std::array<cv::Mat, 4> tag_textures_;
    std::vector<cv::Point2f> src_inner_pts_;

    rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr joint_pub_;
    rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr image_pub_;
    rclcpp::Publisher<geometry_msgs::msg::PoseArray>::SharedPtr gt_state_pub_;
    rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr gt_marker_pub_;
    rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char **argv) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<SimPublisherNode>());
    rclcpp::shutdown();
    return 0;
}
