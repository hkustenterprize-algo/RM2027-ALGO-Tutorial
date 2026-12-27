#include "sentry_tf_pkg/armor_localizer.hpp"
namespace RM2027
{
    armor_localizer::armor_localizer():Node("armor_localizer")
    {
        tf_buffer_=std::make_unique<tf2_ros::Buffer>(this->get_clock());
        tf_listener_=std::make_unique<tf2_ros::TransformListener>(*tf_buffer_,this,false);
        
        pt_sub_=create_subscription<geometry_msgs::msg::PointStamped>
        ("/armor/in_camera",10,
        std::bind(&armor_localizer::trans_pt_callback,this,std::placeholders::_1));
        sample_sub_=create_subscription<sensor_msgs::msg::JointState>("/joint_states"
            ,10,std::bind(&armor_localizer::got_sample_callback,this,std::placeholders::_1));
        pub_world_pt_=create_publisher<geometry_msgs::msg::PointStamped>("/armor/in_world",10);
        marker_=create_publisher<visualization_msgs::msg::Marker>("/armor/marker",10);
    }
    int64_t armor_localizer::stamp_key(builtin_interfaces::msg::Time &t)
    {
        return static_cast<int64_t>(t.sec) * 1000000000LL + static_cast<int64_t>(t.nanosec);
    }
    void armor_localizer::got_sample_callback(const sensor_msgs::msg::JointState::SharedPtr msg)
    {
        joint_sample smp;
        for(size_t i=0;i<msg->name.size();i++)
        {
            if(msg->name[i]=="main_gimbal_joint")smp.q_main=msg->position[i];
            else if(msg->name[i]=="small_yaw_joint")smp.q_yaw=msg->position[i];
            else if(msg->name[i]=="small_pitch_joint")smp.q_pitch=msg->position[i];
        }
        const auto ky=stamp_key(msg->header.stamp);
        sample_buffer_[ky]=smp;

        while(!sample_buffer_.empty()&&sample_buffer_.begin()->first<ky-(long long)(1e9))
            sample_buffer_.erase(sample_buffer_.begin());
    }
    void armor_localizer::chk(int64_t ky,const Eigen::Isometry3d &T_tf)
    {
        auto it=sample_buffer_.find(ky);
        if(it==sample_buffer_.end())return ;
        auto smp=it->second;

        auto trans=[](const Eigen::Vector3d &translation,
        const Eigen::Vector3d &rotat_axis,const double theta)
        {
            Eigen::Isometry3d T=Eigen::Isometry3d::Identity();
            T.translation()=translation;
            T.linear()=Eigen::AngleAxisd(theta,rotat_axis).toRotationMatrix();
            return T;
        };

        auto T_main=trans(Eigen::Vector3d(0,0,0),Eigen::Vector3d(0,0,1),smp.q_main);
        auto T_yaw=trans(Eigen::Vector3d(0.5,0,0),Eigen::Vector3d(0,0,1),smp.q_yaw);
        auto T_pitch=trans(Eigen::Vector3d(-0.1,0,0.1),Eigen::Vector3d(0,1,0),smp.q_pitch);
        auto T_cam=Eigen::Isometry3d::Identity();
        T_cam.translation()=Eigen::Vector3d(0.12,0.0,0.05);

        auto chk_T=T_main*T_yaw*T_pitch*T_cam;

        auto pos_err=(chk_T.translation()-T_tf.translation()).norm();
        auto angle_err=T_tf.linear().transpose()*chk_T.linear();
        auto rot_err=Eigen::AngleAxisd(angle_err).angle();

        const bool flag=(pos_err<1e-3)&&(rot_err<1e-3);
        RCLCPP_INFO_THROTTLE(get_logger(),*get_clock(),1000,"[FK Check] pos_err=%.6f rot_err=%.6f %s",
        pos_err, rot_err, flag? "PASS" : "FAIL");
    }

    void armor_localizer::trans_pt_callback(const geometry_msgs::msg::PointStamped::SharedPtr msg)
    {
        try
        {
            auto tf=tf_buffer_->lookupTransform("world",msg->header.frame_id,tf2::TimePointZero);
            auto chk_tf=tf_buffer_->lookupTransform("base_link",msg->header.frame_id,tf2::TimePointZero);
            const Eigen::Isometry3d T_world_cam=tf2::transformToEigen(tf);
            const Eigen::Isometry3d chk_T=tf2::transformToEigen(chk_tf);
            Eigen::Vector3d p_cam(msg->point.x,msg->point.y,msg->point.z);
            Eigen::Vector3d p_world=T_world_cam*p_cam;
            int64_t ky=stamp_key(chk_tf.header.stamp);

            auto pub_world_msg=geometry_msgs::msg::PointStamped();
            pub_world_msg.point.x=p_world.x(); 
            pub_world_msg.point.y=p_world.y();
            pub_world_msg.point.z=p_world.z();
            pub_world_msg.header.frame_id="world";
            pub_world_msg.header.stamp=msg->header.stamp;
            pub_world_pt_->publish(pub_world_msg);
            
            auto ball_msg=visualization_msgs::msg::Marker();
            ball_msg.action=visualization_msgs::msg::Marker::ADD;
            ball_msg.header.frame_id="world";
            ball_msg.header.stamp=pub_world_msg.header.stamp;
            ball_msg.ns="armor";ball_msg.id=0;
            ball_msg.type=visualization_msgs::msg::Marker::SPHERE;
            ball_msg.pose.orientation.w=1.0;
            ball_msg.pose.position.x=p_world.x();
            ball_msg.pose.position.y=p_world.y();
            ball_msg.pose.position.z=p_world.z();
            
            ball_msg.scale.x=0.18;ball_msg.scale.y=0.18;
            ball_msg.scale.z=0.18;
            ball_msg.color.r=1.0; ball_msg.color.g=0.0;
            ball_msg.color.b=0.0;ball_msg.color.a=1.0;
            
            marker_->publish(ball_msg);
            RCLCPP_INFO_THROTTLE(get_logger(),*get_clock(),1000,"(%.3f %.3f %.3f)->(%.3f %.3f %.3f)",
            p_cam.x(),p_cam.y(),p_cam.z(),p_world.x(),p_world.y(),p_world.z());
            
            chk(ky,chk_T);
        }
        catch(const tf2::TransformException &ex)
        {
            RCLCPP_WARN_THROTTLE(get_logger(),*get_clock(),3000,"tf not ready %s",ex.what());

        }
        
    }   
}
int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<RM2027::armor_localizer>());
  rclcpp::shutdown();
  return 0;
}
