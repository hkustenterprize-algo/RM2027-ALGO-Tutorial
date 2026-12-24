#include<sentry_sim_pkg/sentry_monitor.hpp>
namespace RM2027
{
    sentry_monitor::sentry_monitor():Node("sentry_monitor"),valid_cnt_(0),acc_cnt_(0),rej_cnt_(0)
    {
        subscription_=create_subscription<std_msgs::msg::String>
        ("/sentry/result",10,
        std::bind(&sentry_monitor::subscription_callback,this,std::placeholders::_1));
    }
    void sentry_monitor::subscription_callback(std_msgs::msg::String::SharedPtr msg)
    {
        std::istringstream str_stream(msg->data);
        std::string res,pos,ex;
        if(!(str_stream>>res>>pos)|| (str_stream>>ex))
        {
            RCLCPP_WARN(get_logger(),"invalid message format");return ;
        }
        if(!(res=="ACCEPTED"||res=="REJECTED_COOLDOWN"||res=="REJECTED_SAME_MODE")||!(pos=="MOVE"||pos=="ATTACK"||pos=="DEFENSE"))
        {
            RCLCPP_WARN(get_logger(),"invalid result or posture");return ;
        }
        valid_cnt_++;
        if(res=="ACCEPTED")acc_cnt_++;
        else rej_cnt_++;
        RCLCPP_INFO(get_logger(),"received result=%s posture=%s",res.c_str(),pos.c_str());
        if(valid_cnt_>=6)
        {
            RCLCPP_INFO(get_logger(),"accepted count=%d , rejected count=%d",acc_cnt_,rej_cnt_);
            valid_cnt_=0;acc_cnt_=0;rej_cnt_=0;
        }
        return ;
    }
}
int main(int argc,char **argv)
{
    rclcpp::init(argc,argv);
    auto node=std::make_shared<RM2027::sentry_monitor>();
    rclcpp::spin(node);
    return 0;
}