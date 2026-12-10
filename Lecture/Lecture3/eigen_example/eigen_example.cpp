#include <Eigen/Dense> // 提供矩阵和向量等基础线性代数功能
#include <Eigen/Geometry> // 提供旋转和平移等几何变换功能
#include <iostream>

int main() {
    // 1. 用轴角构造：绕 z 轴转 90 度的旋转
    Eigen::AngleAxisd angle_axis(M_PI / 2.0, Eigen::Vector3d::UnitZ());
    Eigen::Matrix3d rotation_matrix = angle_axis.toRotationMatrix();

    // 2. 转成四元数
    Eigen::Quaterniond quaternion(rotation_matrix);

    // 3. 转成欧拉角（Z-Y-X，返回 yaw, pitch, roll）
    Eigen::Vector3d ypr = rotation_matrix.eulerAngles(2, 1, 0);

    std::cout << "rotation_matrix =\n" << rotation_matrix << "\n\n";
    std::cout << "quaternion = " << quaternion.w() << ", " << quaternion.x() << ", "
              << quaternion.y() << ", " << quaternion.z() << "\n";
    std::cout << "yaw-pitch-roll = " << ypr.transpose() << "\n\n";

    // 4. 拼成齐次变换：旋转加平移
    Eigen::Isometry3d T = Eigen::Isometry3d::Identity();
    T.linear()      = rotation_matrix;
    T.translation() = Eigen::Vector3d(1.0, 0.0, 0.0);

    // 5. 把一个点从 b 系搬到 a 系
    Eigen::Vector3d p_b(1.0, 0.0, 0.0);
    Eigen::Vector3d p_a = T * p_b;
    std::cout << "p_a = " << p_a.transpose() << "\n";

    return 0;
}