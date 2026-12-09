#include <iostream>
#include <vector>

int main() 
{
    // 使用int填充vector
    std::vector<int> int_vec;
    int_vec.push_back(1);
    int_vec.push_back(2);
    for (const auto& val : int_vec) {
        std::cout << val << " ";
    }
    std::cout << "\n";

    // 使用float填充vector
    std::vector<float> float_vec;
    float_vec.push_back(3.14);
    float_vec.push_back(2.71);
    for (const auto& val : float_vec) {
        std::cout << val << " ";
    }
    std::cout << "\n";
}