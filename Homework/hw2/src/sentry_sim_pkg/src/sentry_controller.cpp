// #include<sentry_sim_pkg/sentry_controller.hpp>

// namespace RM2027
// {
//     sentry_controller::sentry_controller(const rclcpp::NodeOptions& option):
//     Node("sentry_controller",option),current_posture_(Posture::MOVE),last_switch_time_ms_(-1),last_valid_time_ms_(-1)
//     {
//         cooldown_sec_=declare_parameter<int>("cooldown_sec",5);
//         subscription_=create_subscription<std_msgs::msg::Int32MultiArray>
//         ("/sentry/request",10,
//         std::bind(&sentry_controller::subscription_callback,this,std::placeholders::_1));
//         publisher_=create_publisher<std_msgs::msg::String>("/sentry/result",10);
//     }
//     void sentry_controller::subscription_callback(std_msgs::msg::Int32MultiArray::SharedPtr msg)
//     {
//         if(msg->data.size()!=2)
//         {
//             RCLCPP_WARN(get_logger(),"数据长度不合法"); return ;
//         }
//         int time_sec=msg->data[0]; int pos=msg->data[1];
//         if(pos<0||pos>2)
//         {
//             RCLCPP_WARN(get_logger(),"姿态不合法"); return ;
//         }
//         if(time_sec<0||time_sec<last_valid_time_ms_)
//         {
//             RCLCPP_WARN(get_logger(),"时间不合法"); return ;
//         }
//         SwitchResult res;
//         last_valid_time_ms_=time_sec;
//         if(static_cast<int>(current_posture_)==pos)
//             res=SwitchResult::REJECTED_SAME_MODE;
//         else if(time_sec<last_switch_time_ms_+cooldown_sec_&&last_switch_time_ms_>=0)
//             res=SwitchResult::REJECTED_COOLDOWN;
//         else
//         {
//             res=SwitchResult::ACCEPTED;
//             last_switch_time_ms_=time_sec;
//             current_posture_=static_cast<Posture>(pos);
//         }
//         auto pub_msg=std_msgs::msg::String();
//         pub_msg.data=ResultToString(res)+" "+PostureToString(current_posture_);
//         publisher_->publish(pub_msg);
//         RCLCPP_INFO(get_logger(),"time=%d tar_pos=%s result=%s",time_sec,PostureToString(static_cast<Posture>(current_posture_)).c_str(),ResultToString(res).c_str());
//     }
// }
// // int main(int argc,char **argv)
// // {
// //     rclcpp::init(argc,argv);
// //     auto node=std::make_shared<RM2027::sentry_controller>();
// //     rclcpp::spin(node);
// //     return 0;
// // }