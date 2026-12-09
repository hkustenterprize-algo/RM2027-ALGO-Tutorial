#include <iostream>
#include <string>

// 模板类示例，表示一个通用的盒子
template <typename T>
class Box {
public:
    Box(T v) : v_(v) {}
    T get() const { return v_; }
private:
    T v_;
};

int main() {
    // 实例化放整数的盒子a
    Box<int> a(42);
    // 实例化放浮点数的盒子b
    Box<double> b(3.14);
    // 实例化放字符串的盒子c
    Box<std::string> c("hello");
    std::cout << a.get() << " " << b.get() << " " << c.get() << "\n";
}