#include <iostream>
#include <memory>
#include <utility>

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

int main()
{
    std::cout << "=== unique_ptr：独占所有权 ===\n";
    std::unique_ptr<Robot> unique_robot = std::make_unique<Robot>(1);
    unique_robot->sayHello();

    // unique_ptr 不能复制；需要用 std::move 把所有权转交给另一个 unique_ptr
    // 下面这行如果不注释就会报错，因为 unique_ptr 不能被复制
    // auto new_owner = unique_robot;
    std::unique_ptr<Robot> new_owner = std::move(unique_robot);
    if (unique_robot == nullptr)
    {
        std::cout << "转移后，原 unique_ptr 为空\n";
    }
    new_owner->sayHello();
    // new_owner 离开作用域析构时会自动销毁所指向的对象 Robot，无需手动 delete

    std::cout << "\n=== shared_ptr：共享所有权 ===\n";
    std::shared_ptr<Robot> first_owner = std::make_shared<Robot>(2);
    {
        // 复制 shared_ptr 会共享同一个对象，并增加对象内部维护的引用计数
        std::shared_ptr<Robot> second_owner = first_owner;
        std::cout << "当前所有者数量: " << first_owner.use_count() << '\n';
        second_owner->sayHello();
    } // second_owner 销毁，引用计数减为 1；Robot 仍由 first_owner 持有

    std::cout << "second_owner 离开作用域后，所有者数量: "
              << first_owner.use_count() << '\n';

    // reset: 让 first_owner 放弃对象所有权，计数再减 1，如果计数为 0，则对象被销毁
    first_owner.reset(); 

    return 0;
}