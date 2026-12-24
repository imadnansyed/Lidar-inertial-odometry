
#include "lio/common/config.hpp"

#include <yaml-cpp/yaml.h>

#include <stdexcept>
#include <cmath>
#include <string>

namespace lio
{
namespace {

template <typename T>
T read(const YAML::Node& section, const char* key, T fallback)
{
    const auto value = section[key];
    return value ? value.as<T>() : fallback;
}

} // namespace

LioConfig LioConfig::load(const std::string& filepath)
{
    const YAML::Node root = YAML::LoadFile(filepath);
    if (!root.IsMap()) {
        throw std::invalid_argument("LIO configuration must be a YAML mapping");
    }

    LioConfig config;

    // ==================================================
    // 1. IMU Configuration
    // ==================================================

    auto imu = root["imu"];

    if (imu)
    {
        config.imu.frequency =
            read(imu, "frequency", config.imu.frequency);

        config.imu.bandwidth =
            read(imu, "bandwidth", config.imu.bandwidth);

        config.imu.frame =
            read(imu, "frame", config.imu.frame);

        config.imu.gravity_magnitude =
            read(imu, "gravity_magnitude", config.imu.gravity_magnitude);
    }

    // ==================================================
    // 2. LiDAR Configuration
    // ==================================================

    auto lidar = root["lidar"];

    if (lidar)
    {
        config.lidar.frequency =
            read(lidar, "frequency", config.lidar.frequency);

        config.lidar.min_range =
            read(lidar, "min_range", config.lidar.min_range);

        config.lidar.max_range =
            read(lidar, "max_range", config.lidar.max_range);

        config.lidar.voxel_size =
            read(lidar, "voxel_size", config.lidar.voxel_size);
    }

    // ==================================================
    // 3. IMU Validation Configuration
    // ==================================================

    auto validation = root["imu_validation"];

    double gap_factor = 3.0;
    if (validation)
    {
        config.imu_validation.max_accel = read(validation, "max_accel", config.imu_validation.max_accel);
        config.imu_validation.max_gyro = read(validation, "max_gyro", config.imu_validation.max_gyro);
        gap_factor = read(validation, "max_gap_factor", gap_factor);
    }
    if (!std::isfinite(gap_factor) || gap_factor <= 0.0)
    {
        throw std::invalid_argument("IMU max_gap_factor must be positive and finite");
    }
    if (config.imu.frequency > 0.0)
    {
        config.imu_validation.max_dt = gap_factor / config.imu.frequency;
    }

    // ==================================================
    // 4. IMU Noise Configuration
    // ==================================================

    auto noise = root["imu_noise"];

    if (noise)
    {
        config.imu_noise.gyro_noise_density =
            read(noise, "gyro_noise_density", config.imu_noise.gyro_noise_density);

        config.imu_noise.accel_noise_density =
            read(noise, "accel_noise_density", config.imu_noise.accel_noise_density);

        config.imu_noise.gyro_bias_random_walk =
            read(noise, "gyro_bias_random_walk", config.imu_noise.gyro_bias_random_walk);

        config.imu_noise.accel_bias_random_walk =
            read(noise, "accel_bias_random_walk", config.imu_noise.accel_bias_random_walk);
    }

    // ==================================================
    // 5. Registration / ICP Configuration
    // ==================================================

    auto registration = root["registration"];

    if (registration)
    {
        config.registration.max_iterations =
            read(registration, "max_iterations", config.registration.max_iterations);

        config.registration.max_correspondence_distance =
            read(registration, "max_correspondence_distance", config.registration.max_correspondence_distance);

        config.registration.transformation_epsilon =
            read(registration, "transformation_epsilon", config.registration.transformation_epsilon);

        config.registration.fitness_epsilon =
            read(registration, "fitness_epsilon", config.registration.fitness_epsilon);

        config.registration.min_correspondences =
            read(registration, "min_correspondences", config.registration.min_correspondences);
        auto& settings = config.registration;
        if (registration["transformation_epsilon"]) {
            settings.translation_epsilon = settings.transformation_epsilon;
            settings.rotation_epsilon = settings.transformation_epsilon;
        }
        settings.source_voxel_size = read(registration, "source_voxel_size", settings.source_voxel_size);
        settings.translation_epsilon = read(registration, "translation_epsilon", settings.translation_epsilon);
        settings.rotation_epsilon = read(registration, "rotation_epsilon", settings.rotation_epsilon);
        settings.normal_neighbors = read(registration, "normal_neighbors", settings.normal_neighbors);
        settings.plane_search_radius = read(registration, "plane_search_radius", settings.plane_search_radius);
        settings.plane_max_deviation = read(registration, "plane_max_deviation", settings.plane_max_deviation);
        settings.plane_max_eigen_ratio = read(registration, "plane_max_eigen_ratio", settings.plane_max_eigen_ratio);
        settings.cache_refresh_distance = read(registration, "cache_refresh_distance", settings.cache_refresh_distance);
        settings.cache_refresh_interval = read(registration, "cache_refresh_interval", settings.cache_refresh_interval);
        const auto rmse = registration["max_iteration_limit_rmse"];
        if (rmse && !rmse.IsNull()) {
            settings.max_iteration_limit_rmse = rmse.as<double>();
        }
    }

    // ==================================================
    // 6. Local Mapping Configuration
    // ==================================================

    auto mapping = root["mapping"];

    if (mapping)
    {
        config.mapping.voxel_size =
            read(mapping, "voxel_size", config.mapping.voxel_size);

        config.mapping.local_map_radius =
            read(mapping, "local_map_radius", config.mapping.local_map_radius);

        config.mapping.max_points_per_voxel =
            read(mapping, "max_points_per_voxel", config.mapping.max_points_per_voxel);
        config.mapping.max_points = read(mapping, "max_points", config.mapping.max_points);
    }

    // ==================================================
    // 7. Gravity Configuration
    // ==================================================

    auto world = root["world"];

    if (world && world["gravity"])
    {
        auto gravity = world["gravity"];

        if (!gravity.IsSequence() || gravity.size() != 3)
        {
            throw std::runtime_error(
                "Gravity must contain exactly 3 values"
            );
        }

        for (int i = 0; i < 3; ++i)
        {
            config.gravity(i) = gravity[i].as<double>();
        }
    }

    // ==================================================
    // 8. Extrinsic Calibration Configuration
    // ==================================================

    auto extrinsics = root["extrinsics"];

    if (extrinsics)
    {
        auto rotation = extrinsics["rotation"];
        auto translation = extrinsics["translation"];

        if (rotation)
        {
            if (!rotation.IsSequence() || rotation.size() != 3)
            {
                throw std::runtime_error(
                    "Extrinsic rotation must be a 3x3 matrix"
                );
            }

            for (int i = 0; i < 3; ++i)
            {
                if (!rotation[i].IsSequence() ||
                    rotation[i].size() != 3)
                {
                    throw std::runtime_error(
                        "Each extrinsic rotation row must contain 3 values"
                    );
                }

                for (int j = 0; j < 3; ++j)
                {
                    config.extrinsics.rotation(i, j) =
                        rotation[i][j].as<double>();
                }
            }
        }

        if (translation)
        {
            if (!translation.IsSequence() ||
                translation.size() != 3)
            {
                throw std::runtime_error(
                    "Extrinsic translation must contain 3 values"
                );
            }

            for (int i = 0; i < 3; ++i)
            {
                config.extrinsics.translation(i) =
                    translation[i].as<double>();
            }
        }

        config.extrinsics.time_offset =
            read(extrinsics, "time_offset", config.extrinsics.time_offset);
    }

    // ==================================================
    // 9. Static IMU initialization
    // ==================================================

    if (const auto section = root["initialization"]) {
        auto& init = config.initialization;
        init.duration = read(section, "duration", init.duration);
        init.max_accel_std = read(section, "max_accel_std", init.max_accel_std);
        init.max_gyro_std = read(section, "max_gyro_std", init.max_gyro_std);
        init.gravity_tolerance = read(section, "gravity_tolerance", init.gravity_tolerance);
        init.max_gyro_norm = read(section, "max_gyro_norm", init.max_gyro_norm);
        init.known_aligned = read(section, "known_aligned", init.known_aligned);
        if (const auto bias = section["accel_bias_prior"]) {
            if (!bias.IsSequence() || bias.size() != 3) {
                throw std::invalid_argument("accel_bias_prior requires three components");
            }
            for (int i = 0; i < 3; ++i) init.accel_bias_prior(i) = bias[i].as<double>();
        }
    }
    if (const auto section = root["initial_uncertainty"]) {
        auto& u = config.initial_uncertainty;
        u.orientation_std = read(section, "orientation_std", u.orientation_std);
        u.position_std = read(section, "position_std", u.position_std);
        u.velocity_std = read(section, "velocity_std", u.velocity_std);
        u.gyro_bias_std = read(section, "gyro_bias_std", u.gyro_bias_std);
        u.accel_bias_std = read(section, "accel_bias_std", u.accel_bias_std);
    }

    // ==================================================
    // 10. Validate Configuration
    // ==================================================

    config.validate();

    return config;
}

void LioConfig::validate() const
{
    const auto positive = [](double value) { return std::isfinite(value) && value > 0.0; };
    const auto nonnegative = [](double value) { return std::isfinite(value) && value >= 0.0; };

    if (!nonnegative(lidar.min_range) || !positive(lidar.max_range) ||
        lidar.max_range <= lidar.min_range || !positive(lidar.voxel_size) ||
        !positive(lidar.frequency)) {
        throw std::invalid_argument("Invalid LiDAR range, voxel size or frequency");
    }
    if (!nonnegative(imu.frequency) || !nonnegative(imu.bandwidth) ||
        (imu.frame != "FRD" && imu.frame != "FLU") || !positive(imu.gravity_magnitude)) {
        throw std::invalid_argument("Invalid IMU frequency, bandwidth, frame or gravity magnitude");
    }
    if (!positive(imu_validation.max_accel) || !positive(imu_validation.max_gyro) ||
        !positive(imu_validation.max_dt)) {
        throw std::invalid_argument("Invalid IMU validation limits");
    }
    const auto& init = initialization;
    if (!positive(init.duration) || !positive(init.max_accel_std) ||
        !positive(init.max_gyro_std) || !positive(init.gravity_tolerance) ||
        !positive(init.max_gyro_norm) || !init.accel_bias_prior.allFinite()) {
        throw std::invalid_argument("Invalid IMU initialization settings");
    }
    const auto& u = initial_uncertainty;
    for (double s : {u.orientation_std, u.position_std, u.velocity_std,
                     u.gyro_bias_std, u.accel_bias_std}) {
        if (!nonnegative(s) || !std::isfinite(s * s)) {
            throw std::invalid_argument("Invalid initial state standard deviation");
        }
    }
    if (!positive(imu_noise.gyro_noise_density) || !positive(imu_noise.accel_noise_density) ||
        !nonnegative(imu_noise.gyro_bias_random_walk) || !nonnegative(imu_noise.accel_bias_random_walk)) {
        throw std::invalid_argument("Invalid IMU noise parameters");
    }
    if (registration.max_iterations <= 0 || registration.min_correspondences < 6 ||
        !positive(registration.max_correspondence_distance) ||
        !nonnegative(registration.source_voxel_size) ||
        !nonnegative(registration.transformation_epsilon) || !nonnegative(registration.fitness_epsilon) ||
        !positive(registration.translation_epsilon) || !positive(registration.rotation_epsilon) ||
        registration.normal_neighbors < 5 || !positive(registration.plane_search_radius) ||
        registration.plane_search_radius < registration.max_correspondence_distance ||
        !positive(registration.plane_max_deviation) ||
        !positive(registration.plane_max_eigen_ratio) || registration.plane_max_eigen_ratio >= 1.0 ||
        !positive(registration.cache_refresh_distance) || registration.cache_refresh_interval <= 0 ||
        (registration.max_iteration_limit_rmse && !positive(*registration.max_iteration_limit_rmse))) {
        throw std::invalid_argument("Invalid scan-to-map registration settings");
    }
    if (!positive(mapping.voxel_size) || !positive(mapping.local_map_radius) ||
        mapping.max_points_per_voxel == 0 || mapping.max_points == 0) {
        throw std::invalid_argument("Invalid local map settings");
    }
    if (!gravity.allFinite() || !positive(gravity.norm()) ||
        !extrinsics.translation.allFinite() || !extrinsics.rotation.allFinite() ||
        !(extrinsics.rotation.transpose() * extrinsics.rotation).isApprox(Eigen::Matrix3d::Identity(), 1e-6) ||
        std::abs(extrinsics.rotation.determinant() - 1.0) > 1e-6 ||
        !std::isfinite(extrinsics.time_offset)) {
        throw std::invalid_argument("Invalid gravity vector or LiDAR-IMU extrinsics");
    }
}

} // namespace lio
