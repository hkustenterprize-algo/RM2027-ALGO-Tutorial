#include "sentry_tf_pkg/armor_localizer.hpp"

namespace RM2027
{

ArmorLocalizer::ArmorLocalizer()
: Node("armor_localizer")
{
    buffer_ = std::make_unique<tf2_ros::Buffer>(this->get_clock());
    listener_ = std::make_unique<tf2_ros::TransformListener>(*buffer_, this, false);

    armor_subscription_ = create_subscription<geometry_msgs::msg::PointStamped>(
        "/armor/in_camera",
        10,
        [this](geometry_msgs::msg::PointStamped::SharedPtr msg){
            lookupTransform(msg);
            // RCLCPP_INFO(get_logger(), "Received: %s", msg->data.c_str());
        }
    );

    joint_subscription_ = create_subscription<sensor_msgs::msg::JointState>(
        "/joint_states",
        10,
        [this](sensor_msgs::msg::JointState::SharedPtr msg){
            jointCallback(msg);
        }
    );

    timer_ = this->create_wall_timer(
        std::chrono::seconds(1),
        [this]() {
            verifyFK();
        }
    );

    in_world_publisher_ = create_publisher<geometry_msgs::msg::PointStamped>("/armor/in_world", 10);
    marker_publisher_ = create_publisher<visualization_msgs::msg::Marker>("/armor/marker", 10);

}


void ArmorLocalizer::lookupTransform(geometry_msgs::msg::PointStamped::SharedPtr msg){

    const auto now = this->now();

    try {
        
        const auto transform = buffer_->lookupTransform("world", msg->header.frame_id, tf2::TimePointZero);  //(target_frame, source_frame, time)
        // const auto & position = transform.transform.translation;
        
        Eigen::Vector3d p_cam(
            msg->point.x,
            msg->point.y,
            msg->point.z
        );

        Eigen::Isometry3d transform_cam2world = tf2::transformToEigen(transform);

        Eigen::Vector3d p_world = transform_cam2world * p_cam;
        

        auto in_world_msg = geometry_msgs::msg::PointStamped();
        in_world_msg.header.stamp = now;
        in_world_msg.header.frame_id = "world";
        in_world_msg.point.x = p_world.x();
        in_world_msg.point.y = p_world.y();
        in_world_msg.point.z = p_world.z();

        auto marker_msg = visualization_msgs::msg::Marker();
        marker_msg.header = in_world_msg.header;
        marker_msg.ns = "armor_estimated";
        marker_msg.id = 0;
        marker_msg.type = visualization_msgs::msg::Marker::SPHERE;
        marker_msg.action = visualization_msgs::msg::Marker::ADD;
        marker_msg.pose.position = in_world_msg.point;
        marker_msg.pose.orientation.w = 1.0;
        marker_msg.scale.x = 0.18;      //球的直径
        marker_msg.scale.y = 0.18;
        marker_msg.scale.z = 0.18;
        marker_msg.color.r = 1.0f;
        marker_msg.color.g = 0.0f;
        marker_msg.color.b = 0.0f;
        marker_msg.color.a = 1.0f;      //不透明度

        in_world_publisher_->publish(in_world_msg);
        marker_publisher_->publish(marker_msg);

        RCLCPP_INFO_THROTTLE(
            get_logger(),
            *get_clock(),
            1000,               //每1000毫秒打印一次
            "p_cam: (%.3f, %.3f, %.3f) -> p_world: (%.3f, %.3f, %.3f)",
            p_cam.x(), p_cam.y(), p_cam.z(),
            p_world.x(), p_world.y(), p_world.z()
        );

    }catch (const tf2::TransformException & ex) {
        RCLCPP_WARN(
            get_logger(), 
            "Waiting for transform %s -> world: %s",
            msg->header.frame_id.c_str(), 
            ex.what()
        );
    }
}

void ArmorLocalizer::jointCallback(sensor_msgs::msg::JointState::SharedPtr msg){
    last_joint_state_ = current_joint_state_;
    current_joint_state_ = msg;
}


bool ArmorLocalizer::computeFK(){

    try{
    const auto transform = buffer_->lookupTransform(
        "base_link", 
        "camera_link", 
        last_joint_state_->header.stamp
    );
    
    double main_angle = last_joint_state_->position[0];
    double yaw_angle = last_joint_state_->position[1];
    double pitch_angle = last_joint_state_->position[2];

    //底盘->主云台
    Eigen::Isometry3d T_base_main = Eigen::Isometry3d::Identity();
    //T.translate(Eigen::Vector3d(0, 0, 0));                //没有设置origin默认平移和初始旋转均为0
    T_base_main.rotate(                                               //添加旋转
        Eigen::AngleAxisd(main_angle, Eigen::Vector3d::UnitZ())
    );

    //主云台到小yaw
    Eigen::Isometry3d T_main_yaw = Eigen::Isometry3d::Identity();
    T_main_yaw.translate(Eigen::Vector3d(0.5, 0, 0));                //添加平移
    T_main_yaw.rotate(                                               //添加旋转
        Eigen::AngleAxisd(yaw_angle, Eigen::Vector3d::UnitZ())
    );

    //小yaw到小pitch
    Eigen::Isometry3d T_yaw_pitch = Eigen::Isometry3d::Identity();
    T_yaw_pitch.translate(Eigen::Vector3d(-0.1, 0, 0.1));                //添加平移
    T_yaw_pitch.rotate(                                               //添加旋转
        Eigen::AngleAxisd(pitch_angle, Eigen::Vector3d::UnitY())
    );

    //小pitch到相机
    Eigen::Isometry3d T_pitch_cam = Eigen::Isometry3d::Identity();
    T_pitch_cam.translate(Eigen::Vector3d(0.12, 0, 0.05));                //添加平移

    T_base_cam_manual_ = T_base_main * T_main_yaw * T_yaw_pitch * T_pitch_cam;

    T_base_cam_tf_ = tf2::transformToEigen(transform);

    return true;

    } catch (const tf2::TransformException & ex) {
        RCLCPP_WARN(get_logger(), "FK Check failed: %s", ex.what());
        return false;
    }
}


void ArmorLocalizer::verifyFK(){

    if(!last_joint_state_ ||
        last_joint_state_->position.size() < 3){
        return;
    }
    
    if (!computeFK()){
        return;
    }

    double error_p = (T_base_cam_manual_.translation() - T_base_cam_tf_.translation()).norm();      //求模长

    Eigen::Matrix3d R_err = T_base_cam_manual_.rotation().transpose() * T_base_cam_tf_.rotation();

    //写法1:
    // double cos_theta =  (R_err.trace() - 1) / 2 ; 
    // double error_r = std::acos(std::clamp(cos_theta, -1.0, 1.0));       //避免浮点误差导致 acos() 输入超出定义域
    //写法2: 直接用轴角
    double error_r = Eigen::AngleAxisd(R_err).angle();

    bool PASS = error_p < 1e-3 && error_r < 1e-3;

    RCLCPP_INFO(
        get_logger(), 
        "[FK Check] position error: %.6e m, "
        "rotation error: %.6e rad, %s",
        error_p,
        error_r,
        PASS? "PASS" : "FAIL"
    );
}

}

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<RM2027::ArmorLocalizer>());
  rclcpp::shutdown();
  return 0;
}