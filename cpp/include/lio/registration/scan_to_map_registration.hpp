
#pragma once

#include "lio/mapping/local_map.hpp"

#include <Eigen/Dense>
#include <cstddef>
#include <limits>

namespace lio {

// ==================================================
// 1. Scan-to-Map Configuration
// ==================================================

struct ScanToMapConfig {

    // ICP iteration settings.
    std::size_t max_iterations = 20;
    std::size_t min_correspondences = 10;

    // Maximum correspondence distance (metres).
    double max_correspondence_distance = 0.5;

    // Optional coarser sampling for optimization. Final metrics use the original scan.
    double source_voxel_size = 0.0;

    // Convergence thresholds.
    double translation_epsilon = 1e-4;
    double rotation_epsilon = 1e-4;

    // Local surface normal estimation.
    std::size_t normal_neighbors = 8;

    double plane_search_radius = 1.0;
    double plane_max_deviation = 0.10;
    double plane_max_eigen_ratio = 0.15;

    // Correspondence caching.
    double cache_refresh_distance = 0.05;
    std::size_t cache_refresh_interval = 3;
};


// ==================================================
// 2. Scan-to-Map Registration Result
// ==================================================

struct ScanToMapResult {

    Eigen::Matrix3d R =
        Eigen::Matrix3d::Identity();

    Eigen::Vector3d t =
        Eigen::Vector3d::Zero();

    bool success = false;
    bool converged = false;

    std::size_t iterations = 0;
    std::size_t optimization_points = 0;
    std::size_t num_correspondences = 0;

    // Valid point-to-plane correspondences.
    std::size_t num_plane_correspondences = 0;

    // Total nearest-neighbor searches.
    std::size_t neighbor_queries = 0;

    // Euclidean mean squared error (m²).
    double fitness =
        std::numeric_limits<double>::infinity();

    // Point-to-plane RMSE (m).
    double plane_rmse =
        std::numeric_limits<double>::infinity();
};


// ==================================================
// 3. Shared Configuration Validation
// ==================================================

void validateScanToMapConfig(
    const ScanToMapConfig& config
);


// ==================================================
// 4. Scan-to-Map Registration
// ==================================================

class ScanToMapRegistration {
public:

    ScanToMapRegistration(
        const LocalMap& map,
        const ScanToMapConfig& config = ScanToMapConfig{}
    );

    ScanToMapResult align(
        const PointCloud& scan,

        const Eigen::Matrix3d& initial_R =
            Eigen::Matrix3d::Identity(),

        const Eigen::Vector3d& initial_t =
            Eigen::Vector3d::Zero()

    ) const;

private:

    const LocalMap& map_;

    ScanToMapConfig config_;

    void validateConfig() const;
};

} // namespace lio
