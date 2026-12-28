#include "sentry_tf_pkg/armor_localizer.hpp"

#include <cmath>
#include <chrono>

namespace RM2027
{
ArmorLocalizer::ArmorLocalizer() : Node("armor_localizer")
{
    //初始化TF2
    tf_buffer_ = std::make_shared<tf2_ros::Buffer>(this->get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

    //订阅与发布
    armor_sub_ = this->create_subscription<geometry_msgs::msg::PointStamped>(
        "/armor/in_camera", 10, std::bind(&ArmorLocalizer::armorCallback, this, std::placeholders::_1));
    joint_sub_ = this->create_subscription<sensor_msgs::msg::JointState>(
        "/joint/states", 10, std::bind(&ArmorLocalizer::jointStateCallback, this, std::placeholders::_1));
    world_pub_ = this->create_publisher<geometry_msgs::msg::PointStamped>("/armor/in_world", 10);
    marker_pub_ = this->create_publisher<visualization_msgs::msg::Marker>("/armor/marker", 10);

    //正运动学校验定时器
    fk_timer_ = this->create_wall_timer(
        std::chrono::milliseconds(1000), std::bind(&ArmorLocalizer::fkCheckCallback, this));
}

void ArmorLocalizer::armorCallback(const geometry_msgs::msg::PointStamped::SharedPtr msg)
{
    geometry_msgs::msg::TransformStamped tf_msg;

    try
    {
        tf_msg = tf_buffer_->lookupTransform("world", msg->header.frame_id, tf2::TimePointZero);
    }
    catch(const tf2::TransformException & e)
    {
        RCLCPP_WARN_THROTTLE(
            this->get_logger(), *this->get_clock(), 1000,
            "lookupTransform world <- %s failed: %s",
            msg->header.frame_id.c_str(), e.what());  
        return;
    }
    
    Eigen::Isometry3d T_world_cam = tf2::transformToEigen(tf_msg.transform);

    Eigen::Vector3d p_cam(msg->point.x, msg->point.y, msg->point.z);

    Eigen::Vector3d p_world = T_world_cam * p_cam;

    //发布in_world消息
    geometry_msgs::msg::PointStamped world_msg;
    world_msg.header.stamp = msg->header.stamp;
    world_msg.header.frame_id = "world";
    world_msg.point.x = p_world.x();
    world_msg.point.y = p_world.y();
    world_msg.point.z = p_world.z();
    world_pub_->publish(world_msg);

    //发布红球
    visualization_msgs::msg::Marker marker;
    marker.header.stamp = msg->header.stamp;
    marker.header.frame_id = "world";
    marker.ns = "armor";
    marker.id = 0;
    marker.type = visualization_msgs::msg::Marker::SPHERE;
    marker.action = visualization_msgs::msg::Marker::ADD;
    marker.pose.position.x = p_world.x();
    marker.pose.position.y = p_world.y();
    marker.pose.position.z = p_world.z();
    marker.pose.orientation.w = 1.0;
    marker.scale.x = 0.18;
    marker.scale.y = 0.18;
    marker.scale.z = 0.18;
    marker.color.r = 1.0f;
    marker.color.g = 0.0f;
    marker.color.b = 0.0f;
    marker.color.a = 1.0f;
    marker_pub_->publish(marker);

    //打印调试信息
    RCLCPP_INFO_THROTTLE(
        this->get_logger(), *this->get_clock(), 1000,
        "p_cam=(%.3f, %.3f, %.3f) -> p_world=(%.3f, %.3f, %.3f)",
        p_cam.x(), p_cam.y(), p_cam.z(),
        p_world.x(), p_world.y(), p_world.z());
}

void ArmorLocalizer::jointStateCallback(
    const sensor_msgs::msg::JointState::SharedPtr msg)
{
    for (size_t i = 0; i < msg->name.size(); ++i)
    {
        if (msg->name[i] == "main_gimbal_joint")
            q_main_ = msg->position[i];
        else if (msg->name[i] == "small_yaw_joint")
            q_yaw_ = msg->position[i];
        else if (msg->name[i] == "small_pitch_joint")
            q_pitch_ = msg->position[i];
    }
    joint_stamp_ = msg->header.stamp;
    has_joint_state_ = true;
}

Eigen::Isometry3d ArmorLocalizer::makeOrigin(
    double x, double y, double z,
    double roll, double pitch, double yaw)
{
    Eigen::Isometry3d T = Eigen::Isometry3d::Identity();
    T.translation() = Eigen::Vector3d(x, y, z);
    T.linear() =
        (Eigen::AngleAxisd(yaw,   Eigen::Vector3d::UnitZ()) *
         Eigen::AngleAxisd(pitch, Eigen::Vector3d::UnitY()) *
         Eigen::AngleAxisd(roll,  Eigen::Vector3d::UnitX()))
            .toRotationMatrix();
    return T;
}

void ArmorLocalizer::fkCheckCallback()
{
    if (!has_joint_state_)
    {
        RCLCPP_WARN_THROTTLE(
            this->get_logger(), *this->get_clock(), 1000,
            "[FK Check] waiting for /joint_states...");
        return;
    }

    //base_link -> main_gimbal_link
    Eigen::Isometry3d T_base_main = makeOrigin(0.0, 0.0, 0.0, 0.0, 0.0, 0.0);
    T_base_main.linear() =
        T_base_main.linear() *
        Eigen::AngleAxisd(q_main_, Eigen::Vector3d::UnitZ()).toRotationMatrix();

    //main_gimbal_link -> small_yaw_link
    Eigen::Isometry3d T_main_yaw = makeOrigin(0.5, 0.0, 0.0, 0.0, 0.0, 0.0);
    T_main_yaw.linear() =
        T_main_yaw.linear() *
        Eigen::AngleAxisd(q_yaw_, Eigen::Vector3d::UnitZ()).toRotationMatrix();

    //small_yaw_link -> small_pitch_link
    Eigen::Isometry3d T_yaw_pitch = makeOrigin(-0.1, 0.0, 0.1, 0.0, 0.0, 0.0);
    T_yaw_pitch.linear() =
        T_yaw_pitch.linear() *
        Eigen::AngleAxisd(q_pitch_, Eigen::Vector3d::UnitY()).toRotationMatrix();

    //small_pitch_link -> camera_link
    Eigen::Isometry3d T_pitch_cam = makeOrigin(0.12, 0.0, 0.05, 0.0, 0.0, 0.0);

    //连乘
    Eigen::Isometry3d T_manual =
        T_base_main * T_main_yaw * T_yaw_pitch * T_pitch_cam;

    geometry_msgs::msg::TransformStamped tf_msg;
    try
    {
        tf_msg = tf_buffer_->lookupTransform(
            "base_link", "camera_link", joint_stamp_);
    }
    catch (const tf2::TransformException & ex)
    {
        RCLCPP_WARN_THROTTLE(
            this->get_logger(), *this->get_clock(), 1000,
            "[FK Check] lookupTransform failed: %s", ex.what());
        return;
    }

    Eigen::Isometry3d T_tf = tf2::transformToEigen(tf_msg.transform);

    double pos_err = (T_manual.translation() - T_tf.translation()).norm();

    Eigen::Matrix3d R_err =
        T_manual.rotation().transpose() * T_tf.rotation();
    double rot_err = Eigen::AngleAxisd(R_err).angle();

    const bool pass = (pos_err < 1e-3) && (rot_err < 1e-3);

    RCLCPP_INFO(
        this->get_logger(),
        "[FK Check] pos_err=%.6f m, rot_err=%.6f rad -> %s",
        pos_err, rot_err, pass ? "PASS" : "FAIL");
}

} //namespace RM2027

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<RM2027::ArmorLocalizer>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}