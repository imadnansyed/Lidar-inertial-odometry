#include "../include/lio/mapping/local_mapping.hpp"

#include <Eigen/Geometry>

#include <cassert>
#include <iostream>

int main()
{
    lio::PointCloud first_scan;
    lio::PointCloud second_scan;

    const Eigen::Matrix3d true_R =
        Eigen::AngleAxisd(
            0.02,
            Eigen::Vector3d::UnitZ()
        ).toRotationMatrix();

    const Eigen::Vector3d true_t(0.08, -0.06, 0.04);

    // Use three separated planes to constrain the point-to-plane pose.
    for (int i = 0; i < 5; ++i) {
        for (int j = 0; j < 5; ++j) {
            const double a = 2.0 + i * 0.15;
            const double b = 2.0 + j * 0.15;
            const Eigen::Vector3d points[] = {{0, a, b}, {a, 0, b}, {a, b, 0}};
            for (const auto& point : points) {
                first_scan.push_back({true_R * point + true_t, 1.0f});
                second_scan.push_back({point, 1.0f});
            }
        }
    }

    // Configure the mapping pipeline.
    lio::LocalMappingConfig config;

    config.map.max_radius = 100.0;
    config.map.max_points = 1000;

    config.registration.max_iterations = 30;
    config.registration.min_correspondences = 10;
    config.registration.max_correspondence_distance = 0.6;
    config.registration.source_voxel_size = 0.25;
    config.registration.translation_epsilon = 1e-8;
    config.registration.rotation_epsilon = 1e-8;

    lio::LocalMapping mapping(config);

    // 1. Process first scan and initialize map.
    const auto first_result = mapping.processScan(
        first_scan,
        Eigen::Matrix3d::Identity(),
        Eigen::Vector3d::Zero()
    );

    assert(first_result.initialized_map);
    assert(first_result.scan_inserted);
    assert(!first_result.registration_attempted);

    assert(mapping.map().size() == first_scan.size());

    std::cout << "First scan initialization passed\n";

    // 2. Process second scan against the map.
    const auto second_result = mapping.processScan(
        second_scan,
        Eigen::Matrix3d::Identity(),
        Eigen::Vector3d::Zero()
    );

    assert(second_result.registration_attempted);
    assert(second_result.registration.success);
    assert(second_result.registration.converged);
    assert(second_result.scan_inserted);
    assert(second_result.registration.optimization_points < second_scan.size());
    assert(second_result.registration.num_correspondences == second_scan.size());

    // 3. Check estimated pose.
    assert(
        (second_result.R - true_R).norm() < 1e-5
    );

    assert(
        (second_result.t - true_t).norm() < 1e-5
    );

    // 4. Check map update.
    assert(
        mapping.map().size() ==
        first_scan.size() + second_scan.size()
    );

    std::cout << "Scan-to-map registration passed\n";

    config.registration.max_iterations = 1;
    lio::LocalMapping strict_mapping(config);
    strict_mapping.processScan(first_scan);
    const auto strict_result = strict_mapping.processScan(second_scan);
    assert(strict_result.registration.success);
    assert(!strict_result.registration.converged);
    assert(!strict_result.scan_inserted);

    config.max_iteration_limit_rmse = 1e-5;
    lio::LocalMapping bounded_mapping(config);
    bounded_mapping.processScan(first_scan);

    auto distorted_scan = second_scan;
    distorted_scan.front().xyz.x() += 0.1;
    const auto distorted_result = bounded_mapping.processScan(distorted_scan);
    assert(distorted_result.registration.success);
    assert(!distorted_result.scan_inserted);
    assert(bounded_mapping.map().size() == first_scan.size());

    // With the rotation known, one point-to-plane step can solve the translation.
    const auto limited_result = bounded_mapping.processScan(
        second_scan, true_R, Eigen::Vector3d::Zero()
    );
    assert(limited_result.registration.success);
    assert(!limited_result.registration.converged);
    assert(limited_result.scan_inserted);
    assert((limited_result.t - true_t).norm() < 1e-5);

    std::cout << "Map insertion passed\n";

    std::cout << "Final map points: "
              << mapping.map().size() << '\n';

    std::cout << "Translation error: "
              << (second_result.t - true_t).norm() << '\n';

    std::cout << "All local mapping tests passed!\n";

    return 0;
}
