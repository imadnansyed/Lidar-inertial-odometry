#include "../include/lio/registration/scan_to_map_registration.hpp"
#include "../include/lio/registration/point_to_plane_icp.hpp"

#include <cmath>
#include <stdexcept>

namespace lio {

void validateScanToMapConfig(
    const ScanToMapConfig& config
)
{
    const auto positive = [](double value) {
        return std::isfinite(value) && value > 0.0;
    };

    if (config.max_iterations == 0) {
        throw std::invalid_argument(
            "Maximum iterations must be positive"
        );
    }

    if (config.min_correspondences < 6) {
        throw std::invalid_argument(
            "Point-to-plane ICP requires at least 6 correspondences"
        );
    }

    if (!positive(config.max_correspondence_distance) ||
        !std::isfinite(config.source_voxel_size) || config.source_voxel_size < 0.0 ||
        !positive(config.translation_epsilon) ||
        !positive(config.rotation_epsilon)) {
        throw std::invalid_argument(
            "Invalid registration thresholds"
        );
    }

    if (config.normal_neighbors < 5 ||
        !positive(config.plane_search_radius) ||
        !positive(config.plane_max_deviation) ||
        !positive(config.plane_max_eigen_ratio) ||
        config.plane_max_eigen_ratio >= 1.0) {
        throw std::invalid_argument(
            "Invalid plane estimation settings"
        );
    }

    if (config.plane_search_radius <
        config.max_correspondence_distance) {
        throw std::invalid_argument(
            "Plane search radius is too small"
        );
    }

    if (!positive(config.cache_refresh_distance) ||
        config.cache_refresh_interval == 0) {
        throw std::invalid_argument(
            "Invalid correspondence cache settings"
        );
    }
}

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
    validateScanToMapConfig(config_);
}

ScanToMapResult ScanToMapRegistration::align(
    const PointCloud& scan,
    const Eigen::Matrix3d& initial_R,
    const Eigen::Vector3d& initial_t
) const
{
    PointToPlaneICP icp;

    return icp.align(
        scan,
        map_,
        config_,
        initial_R,
        initial_t
    );
}

} // namespace lio
