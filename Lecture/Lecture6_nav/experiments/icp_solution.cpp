#include <Eigen/Dense>
#include <Eigen/Geometry>

#include <ceres/ceres.h>
#include <ceres/rotation.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <random>
#include <utility>
#include <vector>

namespace hw6_icp {

using Point = Eigen::Vector3d;
using PointCloud = std::vector<Point>;
using RigidTransform = std::pair<Eigen::Quaterniond, Eigen::Vector3d>;

constexpr int kTetrahedronPoints = 1000;
constexpr int kSpherePoints = 300;

// Generate the same base shape every time, then rotate and translate it.
PointCloud generate_shape(const Eigen::Quaterniond& rotation,
                          const Eigen::Vector3d& translation) {
    std::mt19937 rng(2027);
    std::uniform_real_distribution<double> uniform(0.0, 1.0);
    std::normal_distribution<double> gaussian(0.0, 1.0);

    // Regular tetrahedron centered at the origin, side length = 1.
    const double scale = 1.0 / (2.0 * std::sqrt(2.0));
    const std::array<Point, 4> vertices = {
        scale * Point(1.0, 1.0, 1.0),
        scale * Point(1.0, -1.0, -1.0),
        scale * Point(-1.0, 1.0, -1.0),
        scale * Point(-1.0, -1.0, 1.0),
    };

    static const int faces[4][3] = {
        {0, 1, 2}, {0, 1, 3}, {0, 2, 3}, {1, 2, 3}};

    PointCloud cloud;
    cloud.reserve(kTetrahedronPoints + kSpherePoints);

    // 1000 points on the four triangular faces of the tetrahedron.
    for (int i = 0; i < kTetrahedronPoints; ++i) {
        const int face = static_cast<int>(rng() % 4);
        const double r1 = std::sqrt(uniform(rng));
        const double r2 = uniform(rng);
        const double a = 1.0 - r1;
        const double b = r1 * (1.0 - r2);
        const double c = r1 * r2;
        const Point p = a * vertices[faces[face][0]] +
                        b * vertices[faces[face][1]] +
                        c * vertices[faces[face][2]];
        cloud.push_back(rotation * p + translation);
    }

    // 300 points on a sphere of radius 1/5, centered 3/4 along one edge.
    const Point sphere_center = vertices[0] + 0.75 * (vertices[1] - vertices[0]);
    const double sphere_radius = 0.2;
    for (int i = 0; i < kSpherePoints; ++i) {
        Point direction(gaussian(rng), gaussian(rng), gaussian(rng));
        direction.normalize();
        const Point p = sphere_center + sphere_radius * direction;
        cloud.push_back(rotation * p + translation);
    }
    return cloud;
}

struct RigidAlignmentCost {
    Point source;
    Point target;

    template <typename T>
    bool operator()(const T* const rotation_axis_angle,
                    const T* const translation,
                    T* residual) const {
        T source_point[3] = {T(source.x()), T(source.y()), T(source.z())};
        T rotated[3];
        ceres::AngleAxisRotatePoint(rotation_axis_angle, source_point, rotated);

        // Residual = rotated(source) + translation - target.
        residual[0] = rotated[0] + translation[0] - T(target.x());
        residual[1] = rotated[1] + translation[1] - T(target.y());
        residual[2] = rotated[2] + translation[2] - T(target.z());
        return true;
    }
};

// Ceres scaffold: the student only needs to complete RigidAlignmentCost above.
RigidTransform solve_rigid_alignment(const PointCloud& source,
                                     const PointCloud& target,
                                     const RigidTransform& initial) {
    Eigen::AngleAxisd initial_angle_axis(initial.first);
    Eigen::Vector3d rotation_axis_angle =
        initial_angle_axis.angle() * initial_angle_axis.axis();
    Eigen::Vector3d translation = initial.second;

    ceres::Problem problem;
    for (std::size_t i = 0; i < source.size(); ++i) {
        ceres::CostFunction* cost_function =
            new ceres::AutoDiffCostFunction<RigidAlignmentCost, 3, 3, 3>(
                new RigidAlignmentCost{source[i], target[i]});
        problem.AddResidualBlock(cost_function, nullptr,
                                 rotation_axis_angle.data(),
                                 translation.data());
    }

    ceres::Solver::Options options;
    options.linear_solver_type = ceres::DENSE_QR;
    options.max_num_iterations = 30;
    options.minimizer_progress_to_stdout = false;
    ceres::Solver::Summary summary;
    ceres::Solve(options, &problem, &summary);

    const double angle = rotation_axis_angle.norm();
    Eigen::Quaterniond rotation = Eigen::Quaterniond::Identity();
    if (angle > 1e-12) {
        rotation = Eigen::Quaterniond(
            Eigen::AngleAxisd(angle, rotation_axis_angle / angle));
    }
    return {rotation.normalized(), translation};
}

PointCloud transform_cloud(const PointCloud& cloud, const RigidTransform& transform) {
    PointCloud result;
    result.reserve(cloud.size());
    for (const Point& p : cloud) {
        result.push_back(transform.first * p + transform.second);
    }
    return result;
}

RigidTransform icp_matching(const PointCloud& source, const PointCloud& target) {
    RigidTransform transform = {Eigen::Quaterniond::Identity(), Eigen::Vector3d::Zero()};

    constexpr int kMaxIterations = 30;
    for (int iter = 0; iter < kMaxIterations; ++iter) {
        const PointCloud transformed = transform_cloud(source, transform);
        PointCloud matched_source;
        PointCloud matched_target;
        matched_source.reserve(source.size());
        matched_target.reserve(target.size());

        for (std::size_t i = 0; i < transformed.size(); ++i) {
            double best_distance = std::numeric_limits<double>::max();
            std::size_t best_index = 0;
            for (std::size_t j = 0; j < target.size(); ++j) {
                const double d = (transformed[i] - target[j]).squaredNorm();
                if (d < best_distance) {
                    best_distance = d;
                    best_index = j;
                }
            }
            matched_source.push_back(source[i]);
            matched_target.push_back(target[best_index]);
        }

        const RigidTransform updated =
            solve_rigid_alignment(matched_source, matched_target, transform);
        const double dot =
            std::clamp(std::abs(transform.first.dot(updated.first)), -1.0, 1.0);
        const double rotation_change = 2.0 * std::acos(dot);
        const double translation_change =
            (updated.second - transform.second).norm();
        transform = updated;
        if (rotation_change < 1e-6 && translation_change < 1e-6) {
            break;
        }
    }
    return transform;
}

double rotation_error(const Eigen::Quaterniond& a, const Eigen::Quaterniond& b) {
    const double dot =
        std::clamp(std::abs(a.normalized().dot(b.normalized())), -1.0, 1.0);
    return 2.0 * std::acos(dot);
}

void print_transform(const char* label, const RigidTransform& transform) {
    std::cout << label << " quaternion (w,x,y,z): "
              << transform.first.w() << ", "
              << transform.first.x() << ", "
              << transform.first.y() << ", "
              << transform.first.z()
              << "  translation: " << transform.second.transpose() << "\n";
}

const std::vector<RigidTransform> TRANSFORMS_LIST = {
    {Eigen::Quaterniond(Eigen::AngleAxisd(0.08, Eigen::Vector3d::UnitY())),
     Eigen::Vector3d(0.04, -0.02, 0.03)},
    {Eigen::Quaterniond(Eigen::AngleAxisd(
         0.15, Eigen::Vector3d(1.0, 1.0, 0.0).normalized())),
     Eigen::Vector3d(-0.05, 0.03, 0.02)},
    {Eigen::Quaterniond(Eigen::AngleAxisd(0.22, Eigen::Vector3d::UnitX())),
     Eigen::Vector3d(0.03, 0.05, -0.04)},
};

}  // namespace hw6_icp

int main() {
    using namespace hw6_icp;

    const PointCloud source = generate_shape(Eigen::Quaterniond::Identity(),
                                             Eigen::Vector3d::Zero());
    std::ofstream csv("icp_results.csv");
    if (!csv) {
        std::cerr << "Failed to open icp_results.csv\n";
        return 1;
    }
    csv << "case,cloud,x,y,z\n";
    csv << std::setprecision(9);

    for (std::size_t case_index = 0; case_index < TRANSFORMS_LIST.size(); ++case_index) {
        const RigidTransform& true_transform = TRANSFORMS_LIST[case_index];
        const PointCloud target =
            generate_shape(true_transform.first, true_transform.second);
        const RigidTransform result = icp_matching(source, target);
        const PointCloud aligned = transform_cloud(source, result);

        std::cout << "=== Case " << case_index << " ===\n";
        print_transform("True transform:", true_transform);
        print_transform("ICP transform: ", result);
        std::cout << "Angle error (rad): "
                  << rotation_error(true_transform.first, result.first) << "\n";
        std::cout << "Translation error (m): "
                  << (result.second - true_transform.second).norm() << "\n";

        for (const Point& p : target) {
            csv << case_index << ",target,"
                << p.x() << "," << p.y() << "," << p.z() << "\n";
        }
        for (const Point& p : aligned) {
            csv << case_index << ",aligned,"
                << p.x() << "," << p.y() << "," << p.z() << "\n";
        }
    }

    std::cout << "\nSaved point clouds -> icp_results.csv\n"
              << "Run 'python3 plot_icp.py' to show target and ICP result in 3D.\n";
    return 0;
}
