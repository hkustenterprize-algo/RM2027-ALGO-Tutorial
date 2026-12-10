#include <iostream>
#include <cmath>
#include <iomanip>

// 定义一个机器人类
class Robot
{
    public:
        // 构造函数：在对象被创建时自动调用
        Robot(int _id, double _position_x, double _position_y, double _orientation, double _radius)
            : id_(_id), position_x_(_position_x), position_y_(_position_y), orientation_(_orientation), radius_(_radius) 
        {
            // 初始化机器人，一个机器人被其编号、位置、朝向和装甲板排布半径确定
            std::cout << "Robot created with ID: " << id_ << std::endl;
        }
        
        // 析构函数：在对象被销毁时自动调用
        ~Robot()
        {
            std::cout << "Robot with ID: " << id_ << " destroyed" << std::endl;
        }

        void move(double _delta_x, double _delta_y, double _delta_orientation)
        {
            // 移动机器人，更新其位置和朝向
            position_x_ += _delta_x;
            position_y_ += _delta_y;
            orientation_ += _delta_orientation;
        }

        void printArmorStatus()
        {
            // 对于任意时刻的机器人，其装甲板的位置可以通过中心位置、朝向和排布半径计算得出
            std::cout << std::fixed << std::setprecision(2);
            std::cout << "Robot ID: " << id_ << std::endl;
            std::cout << "Armor 1: [" << position_x_ + radius_ * std::cos(orientation_) << ", " << position_y_ + radius_ * std::sin(orientation_) << "]" << std::endl;
            std::cout << "Armor 2: [" << position_x_ + radius_ * std::cos(orientation_ + M_PI / 2.0) << ", " << position_y_ + radius_ * std::sin(orientation_ + M_PI / 2.0) << "]" << std::endl;
            std::cout << "Armor 3: [" << position_x_ + radius_ * std::cos(orientation_ + M_PI) << ", " << position_y_ + radius_ * std::sin(orientation_ + M_PI) << "]" << std::endl;
            std::cout << "Armor 4: [" << position_x_ + radius_ * std::cos(orientation_ + 3.0 * M_PI / 2.0) << ", " << position_y_ + radius_ * std::sin(orientation_ + 3.0 * M_PI / 2.0) << "]" << std::endl;

        }

    private:
        int id_;
        double position_x_;
        double position_y_;
        double orientation_;
        double radius_;
};

int main()
{
    // 创建机器人实例
    Robot infantry(3, 0.0, 0.0, 0.0, 1.0);
    Robot sentry (7, 2.0, 2.0, 0.0, 1.5);
    infantry.printArmorStatus();
    sentry.printArmorStatus();
    // 移动机器人并打印装甲板状态
    infantry.move(-1.0, -1.0, M_PI / 2.0);
    infantry.printArmorStatus();
    sentry.printArmorStatus();
    return 0;
}