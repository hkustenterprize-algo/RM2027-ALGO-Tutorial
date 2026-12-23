cmake_minimum_required(VERSION 3.16)
project(auto_aim_capstone LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

find_package(Eigen3 REQUIRED)
find_package(OpenCV REQUIRED)

# 公共仿真器与配置库
add_library(auto_aim_sim_core STATIC
    src/simulator.cpp
)
target_include_directories(auto_aim_sim_core PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/include
)
target_link_libraries(auto_aim_sim_core PUBLIC
    Eigen3::Eigen
    ${OpenCV_LIBS}
)
target_compile_options(auto_aim_sim_core PRIVATE -Wall -Wextra -Wno-unused-parameter)

# 学生目标：补全 src/auto_aim_pipeline.cpp 中的 Task 01 ~ Task 05
add_executable(auto_aim_sim
    src/main.cpp
    src/auto_aim_pipeline.cpp
)
target_link_libraries(auto_aim_sim PRIVATE auto_aim_sim_core)
target_compile_options(auto_aim_sim PRIVATE -Wall -Wextra -Wno-unused-parameter)

# 参考实现目标（位于 solution/，默认在 .gitignore 中，仅助教本地存在时编译）
if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/solution/auto_aim_pipeline_answer.cpp")
    add_executable(auto_aim_answer
        src/main.cpp
        solution/auto_aim_pipeline_answer.cpp
    )
    target_link_libraries(auto_aim_answer PRIVATE auto_aim_sim_core)
    target_compile_options(auto_aim_answer PRIVATE -Wall -Wextra -Wno-unused-parameter)
endif()
