#include <iostream>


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
    int id_; // 成员数据是 Robot 对象的一部分，和对象一起存储
};

int main()
{
    // 局部变量通常放在栈上；指针变量本身和它指向的对象是两回事
    // 不指向任何对象的指针仍然可以被定义和存在，也即nullptr
    Robot* heap_robot = nullptr;

    {
        std::cout << "进入内层作用域\n";

        // 自动存储期：进入作用域时构造，离开作用域时自动析构
        Robot stack_robot(1);

        // 动态分配：new 在自由存储区（通常称为堆）创建对象并返回地址
        // 指针变量 heap_robot 在外层作用域，保存堆上对象的地址
        heap_robot = new Robot(2);

        std::cout << "栈对象的地址: " << &stack_robot << '\n';
        std::cout << "指针变量的地址: " << &heap_robot << '\n';
        std::cout << "堆对象的地址: " << heap_robot << '\n';
        stack_robot.sayHello();
        heap_robot->sayHello();

        std::cout << "离开内层作用域\n";
    } // stack_robot 自动析构；heap_robot 指向的对象仍然存在

    // 栈对象 stack_robot 已经超出作用域，不能再访问它(下面一行如果不注释会导致编译错误)
    // stack_robot.sayHello();
    // 堆对象 heap_robot 仍然可以使用，因为它的生命周期由 new/delete 控制，而不是作用域
    heap_robot->sayHello();
    delete heap_robot;       // 析构对象并释放动态分配的内存
    heap_robot = nullptr;    // 避免留下一个指向已释放对象的悬空指针
    std::cout << "堆对象已释放\n";

    // new 与 delete 必须配对；漏掉 delete 会造成内存泄漏，即直到程序结束这块内存都不会被释放，变成“悬空内存”
    return 0;
}