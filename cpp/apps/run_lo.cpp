
#include "../include/lio/preprocessing/preprocessing_pipeline.hpp"
#include "../include/lio/common/se3.hpp"
#include "../include/lio/io/kitti_sequence.hpp"
#include "../include/lio/odometry/trajectory.hpp"
#include "../include/lio/mapping/local_mapping.hpp"
#include "../include/lio/odometry/trajectory_io.hpp"
#include <chrono>
#include <iomanip>
#include <iostream>
#include <filesystem>
#include <cstdlib>
#include <exception>

namespace fs = std::filesystem;

int main(int argc, char* argv[])
try
{
    if (argc > 3) {
        std::cerr << "Usage: lo_app [config.yaml] [sequence-directory]\n";
        return EXIT_FAILURE;
    }

    const fs::path default_config(LIO_DEFAULT_CONFIG_PATH);
    const auto config = lio::LioConfig::load(argc > 1 ? argv[1] : default_config.string());
    lio::PreprocessingPipeline preprocess(config);
    lio::Trajectory trajectory;

    const auto& registration = config.registration;
    lio::LocalMappingConfig mapping_config;
    mapping_config.map.max_radius = config.mapping.local_map_radius;
    mapping_config.map.max_points = config.mapping.max_points;
    auto& scan_to_map = mapping_config.registration;
    scan_to_map.max_iterations = static_cast<std::size_t>(registration.max_iterations);
    scan_to_map.min_correspondences = static_cast<std::size_t>(registration.min_correspondences);
    scan_to_map.max_correspondence_distance = registration.max_correspondence_distance;
    scan_to_map.source_voxel_size = registration.source_voxel_size;
    scan_to_map.translation_epsilon = registration.translation_epsilon;
    scan_to_map.rotation_epsilon = registration.rotation_epsilon;
    scan_to_map.normal_neighbors = static_cast<std::size_t>(registration.normal_neighbors);
    scan_to_map.plane_search_radius = registration.plane_search_radius;
    scan_to_map.plane_max_deviation = registration.plane_max_deviation;
    scan_to_map.plane_max_eigen_ratio = registration.plane_max_eigen_ratio;
    scan_to_map.cache_refresh_distance = registration.cache_refresh_distance;
    scan_to_map.cache_refresh_interval = static_cast<std::size_t>(registration.cache_refresh_interval);
    mapping_config.max_iteration_limit_rmse = registration.max_iteration_limit_rmse;
    lio::LocalMapping local_map(mapping_config);

    const fs::path sequence_path = argc > 2
        ? fs::path(argv[2]) : default_config.parent_path().parent_path().parent_path() / "data";
    lio::KittiSequence kitti_sequence(sequence_path, config.lidar.frequency);
    kitti_sequence.load();

    const auto& scans = kitti_sequence.scans();

    const std::size_t num_scans = scans.size();

    std::cout << "Number of scans: "
              << num_scans << std::endl;

    if (num_scans == 0)
        return EXIT_FAILURE;

    // 3. Initial pose
    lio::SE3 pose = lio::SE3::Identity();
    lio::SE3 relative_motion = lio::SE3::Identity();

    // 4. Process first scan
    lio::LidarScan first_scan =
        preprocess.process(scans[0]);


    // Initialize local map
    local_map.processScan(first_scan.points, pose.rotation(), pose.translation());

    trajectory.addPose(first_scan.timestamp_ns, pose);

    // 5. Process remaining scans
    for (std::size_t i = 1; i < num_scans; ++i)
    {
        lio::LidarScan current_scan =
            preprocess.process(scans[i]);

        // Use the last scan-to-scan motion as the ICP initial guess.
        const lio::SE3 predicted_pose = pose * relative_motion;
        const auto registration_start = std::chrono::steady_clock::now();
        const auto result = local_map.processScan(
            current_scan.points, predicted_pose.rotation(), predicted_pose.translation()
        );
        const double elapsed_ms = std::chrono::duration<double, std::milli>(
            std::chrono::steady_clock::now() - registration_start
        ).count();

        std::cout << std::fixed << std::setprecision(3)
                  << "\nScan: " << i
                  << "\nSource points: " << current_scan.points.size()
                  << "\nOptimization points: " << result.registration.optimization_points
                  << "\nMap points: " << local_map.map().size()
                  << "\nIterations: " << result.registration.iterations
                  << "\nNeighbor queries: " << result.registration.neighbor_queries
                  << "\nNearest correspondences: " << result.registration.num_correspondences
                  << "\nPlane correspondences: " << result.registration.num_plane_correspondences
                  << "\nEuclidean RMSE: " << std::sqrt(result.registration.fitness) << " m"
                  << "\nPlane RMSE: " << result.registration.plane_rmse << " m"
                  << "\nRegistration + mapping: " << elapsed_ms << " ms\n";

        if (!result.scan_inserted)
        {
            std::cerr << "Registration failed at scan " << i
                      << " after " << result.registration.iterations
                      << " iterations (" << result.registration.num_correspondences
                      << " correspondences, fitness " << result.registration.fitness
                      << ")\n";
            return EXIT_FAILURE;
        }

        const lio::SE3 current_pose(result.R, result.t);
        relative_motion = pose.inverse() * current_pose;
        pose = current_pose;

        trajectory.addPose(
            current_scan.timestamp_ns,
            current_pose
        );

        std::cout << "Processed scan: "
                  << i << "/" << num_scans - 1;
        if (!result.registration.converged) {
            std::cout << " (accepted at ICP iteration limit)";
        }
        std::cout << std::endl;
    }

    // 6. Save trajectory
    lio::TrajectoryWriter trajectory_io;

    trajectory_io.writeKITTI(
        trajectory,
        "trajectory.txt"
    );

    std::cout << "Trajectory saved!" << std::endl;
    return EXIT_SUCCESS;
}
catch (const std::exception& error)
{
    std::cerr << "LO failed: " << error.what() << '\n';
    return EXIT_FAILURE;
}
