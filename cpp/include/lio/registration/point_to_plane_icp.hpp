#pragma once

#include "lio/common/types.hpp"
#include "lio/registration/scan_to_map_registration.hpp"

#include <Eigen/Dense>
#include <cstddef>

namespace lio {

struct PointToPlaneResult {

    Eigen::Matrix3d R =
        Eigen::Matrix3d::Identity();

    Eigen::Vector3d t =
        Eigen::Vector3d::Zero();

    double rmse = 0.0;

    std::size_t iterations = 0;
    std::size_t num_correspondences = 0;

    bool converged = false;
};

class PointToPlaneICP {
public:

    // Original standalone ICP.
    PointToPlaneResult align(
        const PointCloud& source,
        const PointCloud& target,
        double max_correspondence_distance,
        std::size_t max_iterations = 30,
        double tolerance = 1e-6,
        std::size_t normal_neighbors = 10
    ) const;

    // Optimized scan-to-map ICP.
    ScanToMapResult align(
        const PointCloud& source,
        const LocalMap& map,
        const ScanToMapConfig& config,
        const Eigen::Matrix3d& initial_R,
        const Eigen::Vector3d& initial_t
    ) const;
};

} // namespace lio