#include "../include/lio/registration/scan_to_map_registration.hpp"

#include <Eigen/Geometry>

#include <cassert>
#include <cmath>
#include <iostream>

int main()
{
    // 1. Generate a synthetic scan.
    lio::PointCloud source_scan;
    lio::PointCloud target_map;

    const Eigen::Matrix3d true_R =
        Eigen::AngleAxisd(
            0.02,
            Eigen::Vector3d::UnitZ()
        ).toRotationMatrix();

    const Eigen::Vector3d true_t(0.08, -0.06, 0.04);

    // Separate the plane patches so every fitted neighborhood has a known normal.
    for (int i = 0; i < 20; ++i) {
        for (int j = 0; j < 20; ++j) {
            const double a = 2.0 + i * 0.15;
            const double b = 2.0 + j * 0.15;
            const Eigen::Vector3d points[] = {{0, a, b}, {a, 0, b}, {a, b, 0}};
            for (const auto& point : points) {
                source_scan.push_back({point, 1.0f});
                target_map.push_back({true_R * point + true_t, 1.0f});
            }
        }
    }

    // 2. Initialize local map with target points.
    lio::LocalMapConfig map_config;
    map_config.max_radius = 100.0;
    map_config.max_points = target_map.size();

    lio::LocalMap map(map_config);

    map.initialize(
        target_map,
        Eigen::Matrix3d::Identity(),
        Eigen::Vector3d::Zero()
    );

    // 3. Configure scan-to-map registration.
    lio::ScanToMapConfig config;
    config.max_iterations = 30;
    config.min_correspondences = 10;
    config.max_correspondence_distance = 0.6;
    config.translation_epsilon = 1e-8;
    config.rotation_epsilon = 1e-8;

    lio::ScanToMapRegistration registration(map, config);

    // 4. Start with an approximate pose.
    const auto result = registration.align(
        source_scan,
        Eigen::Matrix3d::Identity(),
        Eigen::Vector3d::Zero()
    );

    // 5. Validate estimated pose.
    assert(result.success);
    assert(result.converged);

    assert(
        (result.R - true_R).norm() < 1e-5
    );

    assert(
        (result.t - true_t).norm() < 1e-5
    );

    std::cout << "Correspondences: "
              << result.num_correspondences << '\n';

    std::cout << "Iterations: "
              << result.iterations << '\n';

    std::cout << "Fitness: "
              << result.fitness << '\n';

    std::cout << "Translation error: "
              << (result.t - true_t).norm() << '\n';

    std::cout << "Rotation matrix error: "
              << (result.R - true_R).norm() << '\n';

    std::cout << "Scan-to-map registration test passed!\n";

    return 0;
}
