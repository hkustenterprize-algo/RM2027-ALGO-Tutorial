// #include<sentry_sim_pkg/command_simulator.hpp>

// namespace RM2027
// {
//     command_simulator::command_simulator(const rclcpp::NodeOptions& option):
//         Node("command_simulator",option),msg_cnt(0),round_offset_sec(0)
//         {
//             publish_period_ms_=declare_parameter<int>("publish_period_ms",2000);
//             publisher_=create_publisher<std_msgs::msg::Int32MultiArray>
//             ("/sentry/request",10);
//             timer_=create_wall_timer
//             (
//                 std::chrono::milliseconds(publish_period_ms_),
//                 std::bind(&command_simulator::publish_callback,this)
//             );
//         }

//     void command_simulator::publish_callback()
//     {
//         auto message=std_msgs::msg::Int32MultiArray();
//         message.data={sim_tim_[msg_cnt]+round_offset_sec,sim_pos_[msg_cnt]};
//         msg_cnt++;
//         if(msg_cnt>=6){msg_cnt=0;round_offset_sec+=20;}
//         publisher_->publish(message);
//         RCLCPP_INFO(get_logger(),"sim_time=%d, tar_pos=%s",message.data[0],PostureToString(static_cast<Posture>(message.data[1])).c_str());
//     }
// }
// // int main(int argc,char **argv)
// // {
// //     rclcpp::init(argc,argv);
// //     auto node=std::make_shared<RM2027::command_simulator>();
// //     rclcpp::spin(node);
// //     return 0;
// // }