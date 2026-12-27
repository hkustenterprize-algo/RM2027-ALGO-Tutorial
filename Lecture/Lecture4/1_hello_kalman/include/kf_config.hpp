#pragma once

#include <fstream>
#include <sstream>
#include <string>

// 卡尔曼滤波器参数结构体（与 config/kf_params.yaml 一一对应）
struct KfParams {
    double P_pos = 0.5;            // 初始位置方差
    double P_vel = 20.0;           // 初始速度方差（初始速度未知，给大 1~2 个数量级）
    double Q_pos = 0.05;           // 过程噪声：位置扰动方差
    double Q_vel = 5.0;            // 过程噪声：速度扰动方差
    double R_pos = 0.002;          // 测量噪声：单帧位置观测方差
    double predict_horizon = 0.20; // 提前量预测时间（秒）
};

// 从简单的 key: value 配置文件读取参数（读取失败时自动回退默认值）
inline KfParams loadParams(const std::string &path) {
    KfParams params;
    std::ifstream file(path);
    if (!file.is_open()) return params;

    std::string line;
    while (std::getline(file, line)) {
        auto hash = line.find('#');
        if (hash != std::string::npos) line = line.substr(0, hash);
        auto colon = line.find(':');
        if (colon == std::string::npos) continue;

        std::string key = line.substr(0, colon);
        key.erase(0, key.find_first_not_of(" \t"));
        key.erase(key.find_last_not_of(" \t") + 1);

        double val = 0.0;
        std::istringstream iss(line.substr(colon + 1));
        if (!(iss >> val)) continue;

        if (key == "P_pos")                params.P_pos = val;
        else if (key == "P_vel")           params.P_vel = val;
        else if (key == "Q_pos")           params.Q_pos = val;
        else if (key == "Q_vel")           params.Q_vel = val;
        else if (key == "R_pos")           params.R_pos = val;
        else if (key == "predict_horizon") params.predict_horizon = val;
    }
    return params;
}
