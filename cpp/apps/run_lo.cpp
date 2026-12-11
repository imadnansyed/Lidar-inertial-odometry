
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

namespace fs = std::filesystem;

int main()
{
    // 1. Create modules
    lio::LioConfig config;

    lio::PreprocessingPipeline preprocess(config);
    
    lio::Trajectory trajectory;

    // init local map with config
    lio::LocalMappingConfig mapping_config;

    // Existing settings.
    mapping_config.registration.max_iterations = 30;
    mapping_config.registration.min_correspondences = 1000;

    mapping_config.registration.max_correspondence_distance = 0.5;
    mapping_config.registration.source_voxel_size = 0.4;

    mapping_config.registration.translation_epsilon = 1e-3;
    mapping_config.registration.rotation_epsilon = 1e-4;

    mapping_config.max_iteration_limit_rmse = 0.30;

    // New plane estimation settings.
    mapping_config.registration.normal_neighbors = 8;

    mapping_config.registration.plane_search_radius = 1.0;
    mapping_config.registration.plane_max_deviation = 0.10;
    mapping_config.registration.plane_max_eigen_ratio = 0.15;

    // New correspondence cache settings.
    mapping_config.registration.cache_refresh_distance = 0.05;
    mapping_config.registration.cache_refresh_interval = 8;

    lio::LocalMapping local_map(mapping_config);

    // 2. Load KITTI sequence
    fs::path sequence_path =
        "E:\\Workspace\\PC\\AI Engineer\\cv\\projects\\VO and SLAM\\LIO Master 01\\Lidar-inertial-odometry\\\\data\\";

    lio::KittiSequence kitti_sequence(sequence_path);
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
