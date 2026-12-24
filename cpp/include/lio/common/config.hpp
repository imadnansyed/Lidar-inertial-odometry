
#pragma once

#include <Eigen/Dense>
#include <cstddef>
#include <optional>
#include <string>

namespace lio
{

// LiDAR preprocessing parameters
struct LidarConfig
{
    double min_range{1.0};
    double max_range{100.0};
    double voxel_size{0.2};

    double frequency{10.0};
};

// ICP registration parameters
struct RegistrationConfig
{
    int max_iterations{30};

    double max_correspondence_distance{1.0};
    double transformation_epsilon{1e-6};
    double fitness_epsilon{1e-6};

    int min_correspondences{20};
    double source_voxel_size{0.0};
    double translation_epsilon{1e-4};
    double rotation_epsilon{1e-4};
    int normal_neighbors{8};
    double plane_search_radius{1.0};
    double plane_max_deviation{0.10};
    double plane_max_eigen_ratio{0.15};
    double cache_refresh_distance{0.05};
    int cache_refresh_interval{3};
    std::optional<double> max_iteration_limit_rmse;
};

// IMU sensor parameters
struct ImuConfig
{
    double frequency{};
    double bandwidth{};

    std::string frame{"FRD"};

    double gravity_magnitude{9.81};
};

// IMU noise parameters
struct ImuNoiseConfig
{
    double gyro_noise_density{0.0002};
    double accel_noise_density{0.002};

    double gyro_bias_random_walk{0.00001};
    double accel_bias_random_walk{0.0001};
};

// IMU validation parameters
struct ImuValidationConfig
{
    double max_accel{156.96};
    double max_gyro{34.9066};
    double max_dt{0.015};
};

struct InitializationConfig
{
    double duration{5.0};
    double max_accel_std{0.1};
    double max_gyro_std{0.01};
    double gravity_tolerance{0.2};
    double max_gyro_norm{0.05};
    bool known_aligned{false};
    Eigen::Vector3d accel_bias_prior = Eigen::Vector3d::Zero();
};

struct InitialUncertainty
{
    double orientation_std{0.01};
    double position_std{0.10};
    double velocity_std{0.05};
    double gyro_bias_std{0.001};
    double accel_bias_std{0.01};
};

// LiDAR-IMU extrinsic calibration
struct ExtrinsicConfig
{
    Eigen::Matrix3d rotation =
        Eigen::Matrix3d::Identity();

    Eigen::Vector3d translation =
        Eigen::Vector3d::Zero();

    double time_offset{};
};

// Local mapping parameters
struct MappingConfig
{
    double voxel_size{0.4};
    double local_map_radius{50.0};

    std::size_t max_points_per_voxel{20};
    std::size_t max_points{200000};
};

// Main LIO configuration
struct LioConfig
{
    ImuConfig imu;
    LidarConfig lidar;

    ImuNoiseConfig imu_noise;
    ImuValidationConfig imu_validation;
    InitializationConfig initialization;
    InitialUncertainty initial_uncertainty;

    RegistrationConfig registration;
    MappingConfig mapping;

    ExtrinsicConfig extrinsics;

    Eigen::Vector3d gravity =
        Eigen::Vector3d(0.0, 0.0, -9.81);

    // Load configuration from YAML
    static LioConfig load(
        const std::string& filepath
    );

    // Validate configuration parameters
    void validate() const;
};

} // namespace lio
