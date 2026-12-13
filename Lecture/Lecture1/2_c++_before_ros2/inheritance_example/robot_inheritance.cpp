#include <iostream>

// 基类 Robot，表示所有机器人的通用属性和行为
class Robot
{
    public:
        // explicit 关键字用于防止构造函数被隐式调用（如 Robot r = 3;），避免意外的类型转换
        explicit Robot(int _id)
        {
            id_ = _id;
        }

    private:
        int id_;
};

// 子类 DogInfantry，表示具有狗腿的步兵机器人
class DogInfantry : public Robot
{
    public:
        // 子类构造函数，必须先调用基类构造函数，然后初始化子类特有的成员变量
        DogInfantry(int _id, double _leg_length) : Robot(_id), leg_length_(_leg_length)
        {
            std::cout << "狗腿 created with ID: " << _id << std::endl;
        }

        // 子类特有的行为函数, 狗腿可以上楼梯
        void climbStairs()
        {
            std::cout << "狗腿 climbing stairs." << std::endl;
        }

    private:
        // 子类特有的成员变量，基类已有的成员变量（id_）不需要重复定义
        double leg_length_;
};

// 子类 Sentry，表示哨兵机器人
class Sentry : public Robot
{
    public:
        Sentry(int _id) : Robot(_id)
        {
            std::cout << "哨兵 created with ID: " << _id << std::endl;
        }
        
        enum class PatrolMode
        {
            ATTACK,
            DEFENSE,
            MOVE
        };

        // 子类特有的行为函数, 哨兵可以切换巡逻模式
        void switchPatrolMode(PatrolMode mode)
        {
            patrol_mode_ = mode;
            std::cout << "哨兵 switched patrol mode to " << static_cast<int>(mode) << "." << std::endl;
        }

    private:
        PatrolMode patrol_mode_ = PatrolMode::MOVE;
};

int main()
{
    Sentry sentry(7);
    DogInfantry dogInfantry(3, 1.2);
    sentry.switchPatrolMode(Sentry::PatrolMode::ATTACK);
    sentry.switchPatrolMode(Sentry::PatrolMode::DEFENSE);
    sentry.switchPatrolMode(Sentry::PatrolMode::MOVE);
    dogInfantry.climbStairs();
}