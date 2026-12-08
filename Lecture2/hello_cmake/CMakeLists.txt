cmake_minimum_required(VERSION 3.10) # 指定 CMake 最低版本要求
# 声明项目名称
project(hello_cmake)

# 声明头文件搜索路径
include_directories(includes)

# 声明需要生成的可执行文件及其源文件
add_executable(hello_cmake
    src/cmake_learn.cpp
    tools/hello.cpp
)