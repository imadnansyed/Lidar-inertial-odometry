#include "../include/lio/registration/scan_to_map_registration.hpp"

#include "../include/lio/registration/point_to_plane_icp.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace lio {

ScanToMapRegistration::ScanToMapRegistration(
    const LocalMap& map,
    const ScanToMapConfig& config
)
    : map_(map),
      config_(config)
{
    validateConfig();
}

void ScanToMapRegistration::validateConfig() const
{
    if (config_.max_iterations == 0) {
        throw std::invalid_argument(
            "Maximum iterations must be greater than zero"
        );
    }

    if (config_.min_correspondences < 3) {
        throw std::invalid_argument(
            "At least three correspondences are required"
        );
    }

    if (config_.max_correspondence_distance <= 0.0 ||
        config_.translation_epsilon <= 0.0 ||
        config_.rotation_epsilon <= 0.0) {
        throw std::invalid_argument(
            "Registration thresholds must be positive"
        );
    }
}

ScanToMapResult ScanToMapRegistration::align(
    const PointCloud& scan,
    const Eigen::Matrix3d& initial_R,
    const Eigen::Vector3d& initial_t
) const
{
    ScanToMapResult result;

    result.R = initial_R;
    result.t = initial_t;

    if (!initial_R.allFinite() || !initial_t.allFinite()) {
        throw std::invalid_argument(
            "Invalid initial pose"
        );
    }

    if (map_.size() < 3) {
        return result;
    }

    // The solver starts at identity. Place the source at the supplied pose first.
    PointCloud predicted_scan;
    predicted_scan.reserve(scan.size());
    for (const auto& point : scan) {
        const Eigen::Vector3d xyz = initial_R * point.xyz + initial_t;
        if (xyz.allFinite()) {
            predicted_scan.push_back({xyz, point.intensity});
        }
    }
    if (predicted_scan.size() < std::max<std::size_t>(6, config_.min_correspondences)) {
        return result;
    }

    PointToPlaneResult fit;
    try {
        fit = PointToPlaneICP{}.align(
            predicted_scan, map_.points(),
            config_.max_correspondence_distance, config_.max_iterations,
            std::min(config_.translation_epsilon, config_.rotation_epsilon)
        );
    } catch (const std::runtime_error&) {
        return result;
    }

    result.iterations = fit.iterations;
    result.num_correspondences = fit.num_correspondences;
    if (fit.num_correspondences < config_.min_correspondences ||
        !fit.R.allFinite() || !fit.t.allFinite() || !std::isfinite(fit.rmse)) {
        return result;
    }

    result.R = fit.R * initial_R;
    result.t = fit.R * initial_t + fit.t;
    if (!result.R.allFinite() || !result.t.allFinite()) {
        return result;
    }

    // LocalMapping uses the Euclidean inlier RMSE for its insertion decision.
    double squared_error = 0.0;
    result.num_correspondences = 0;
    for (const auto& point : predicted_scan) {
        const Eigen::Vector3d aligned = fit.R * point.xyz + fit.t;
        const auto neighbors = map_.nearestKSearch(
            aligned, 1, config_.max_correspondence_distance
        );
        if (!neighbors.empty()) {
            squared_error += (aligned - neighbors.front().point).squaredNorm();
            ++result.num_correspondences;
        }
    }
    if (result.num_correspondences < config_.min_correspondences) {
        return result;
    }

    result.fitness = squared_error / static_cast<double>(result.num_correspondences);
    result.success = std::isfinite(result.fitness);
    result.converged = result.success && fit.converged;
    return result;
}

} // namespace lio
