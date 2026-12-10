#include <iostream>

// 使用检测内存泄漏的编译配置: g++ -g -O0 -fsanitize=address -fno-omit-frame-pointer memory_leak.cpp -o memory_leak
// 运行并检测内存泄漏： ASAN_OPTIONS=detect_leaks=1 ./memory_leak

class Robot
{
public:
    explicit Robot(int id) : id_(id)
    {
        std::cout << "Robot " << id_ << " 构造\n";
    }

    ~Robot()
    {
        std::cout << "Robot " << id_ << " 析构\n";
    }

    void sayHello() const
    {
        std::cout << "我是 Robot " << id_ << '\n';
    }

private:
    int id_;
};

void createRobot()
{
    Robot* robot = new Robot(1);
    robot->sayHello();

    // 故意不调用 delete，只用于演示内存泄漏
    // 函数结束后指针变量消失，堆对象仍然存在，但程序失去了访问它的地址
}

int main()
{
    createRobot();
    std::cout << "函数已返回，Robot 没有析构，发生了内存泄漏\n";

    // 程序退出时操作系统通常会回收内存，但不会因此调用 Robot 的析构函数
    // 实际程序应及时释放资源，或使用智能指针管理
    return 0;
}
