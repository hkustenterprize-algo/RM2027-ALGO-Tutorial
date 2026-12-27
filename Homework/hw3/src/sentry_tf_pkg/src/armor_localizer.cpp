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
        pub_world_pt_=create_publisher<geometry_msgs::msg::PointStamped>("/armor/in_world",10);
        marker_=create_publisher<visualization_msgs::msg::Marker>("/armor/marker",10);
    }

    void armor_localizer::trans_pt_callback(const geometry_msgs::msg::PointStamped::SharedPtr msg)
    {
        try
        {
            auto tf=tf_buffer_->lookupTransform("world",msg->header.frame_id,tf2::TimePointZero);
            const Eigen::Isometry3d T_world_cam=tf2::transformToEigen(tf);
            Eigen::Vector3d p_cam(msg->point.x,msg->point.y,msg->point.z);
            Eigen::Vector3d p_world=T_world_cam*p_cam;
            
            auto pub_world_msg=geometry_msgs::msg::PointStamped();
            pub_world_msg.point.x=p_world.x(); 
            pub_world_msg.point.y=p_world.y();
            pub_world_msg.point.z=p_world.z();
            pub_world_msg.header.frame_id="world";
            pub_world_msg.header.stamp=this->now();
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
