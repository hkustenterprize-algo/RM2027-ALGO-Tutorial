#include <iostream>
#include <string>
#include <vector>

namespace Embedded
{
    const std::string XZH = "XU, Zihao";
}

int main()
{
    // 1. auto：让编译器根据初始化表达式推导类型，不代表类型可以随意改变
    auto id = 3;                  // int
    auto speed = 1.5;             // double
    auto name = std::string("sentry"); // std::string
    std::cout << "auto: " << id << ", " << speed << ", " << name << '\n';

    // 在类型确定的情况下使用auto避免重复写很多次长类型名
    std::vector<std::string> scores{"a", "b", "c"};
    // const auto& 避免复制元素，也不允许通过这个引用修改元素
    for (const auto& score : scores)
    {
        std::cout << score << ' ';
    }
    std::cout << '\n';

    // 2. :: 是作用域解析符：从指定的命名空间或类中查找名字，读作“X中的Y”
    // 嵌入式的XZH是徐子皓，这里（算法）的XZH是肖志昊
    const std::string id_ = "XIAO, Zhihao";
    std::cout << "Embedded XZH: " << Embedded::XZH << '\n';
    std::cout << "local(Algo) XZH: " << id_ << '\n';

    // 3. lambda函数：可以保存在变量里的匿名函数，格式为 [捕获](参数) { 函数体 }。
    int bonus = 5;
    auto add_bonus = [bonus](int score) { return score + bonus; }; // 按值捕获
    auto increase_bonus = [&bonus]() { return ++bonus; };                  // 按引用捕获
    // add_bonus 保存的是创建时的副本，外面的bonus仍然是 5
    std::cout << "add_bonus(10): " << add_bonus(10) << ", bonus = " << bonus << '\n';
    // increase_bonus 会修改外面的 bonus
    std::cout << "increase_bonus(): " << increase_bonus() << ", bonus = " << bonus << '\n';

    return 0;
}