
#include "../include/lio/registration/correspondence.hpp"
#include "../include/lio/registration/scan_to_map_registration.hpp"
#include "../include/lio/mapping/local_map.hpp"

#include <Eigen/Eigenvalues>

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace lio {

// ==================================================
// 1. Local Plane Estimation
// ==================================================

namespace {

bool fitPlane(
    const std::vector<MapNeighbor>& neighbors,
    const ScanToMapConfig& config,
    Eigen::Vector3d& center,
    Eigen::Vector3d& normal
)
{
    // A local plane requires enough neighboring points.
    if (neighbors.size() < 5) {
        return false;
    }

    // --------------------------------------------------
    // 1. Calculate neighborhood centroid.
    // --------------------------------------------------

    center.setZero();

    for (const auto& neighbor : neighbors) {

        if (!neighbor.point.allFinite()) {
            return false;
        }

        center += neighbor.point;
    }

    const double count =
        static_cast<double>(neighbors.size());

    center /= count;

    // --------------------------------------------------
    // 2. Calculate covariance matrix.
    // --------------------------------------------------

    Eigen::Matrix3d covariance =
        Eigen::Matrix3d::Zero();

    for (const auto& neighbor : neighbors) {

        const Eigen::Vector3d d =
            neighbor.point - center;

        covariance.noalias() += d * d.transpose();
    }

    covariance /= count;

    if (!covariance.allFinite()) {
        return false;
    }

    // --------------------------------------------------
    // 3. Eigendecomposition.
    // --------------------------------------------------

    Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> solver;

    // Direct solver optimized for small symmetric matrices.
    solver.computeDirect(
        covariance,
        Eigen::ComputeEigenvectors
    );

    if (solver.info() != Eigen::Success ||
        !solver.eigenvalues().allFinite()) {

        return false;
    }

    // Eigenvalues are sorted in ascending order.
    const Eigen::Vector3d eigenvalues =
        solver.eigenvalues();

    const double lambda0 =
        std::max(0.0, eigenvalues(0));

    const double lambda1 =
        eigenvalues(1);

    // --------------------------------------------------
    // 4. Reject point-like and line-like neighborhoods.
    // --------------------------------------------------

    if (lambda1 <= 1e-6) {
        return false;
    }

    // --------------------------------------------------
    // 5. Reject non-planar neighborhoods.
    // --------------------------------------------------

    const double eigen_ratio =
        lambda0 / lambda1;

    if (eigen_ratio > config.plane_max_eigen_ratio) {
        return false;
    }

    // --------------------------------------------------
    // 6. Extract surface normal.
    // --------------------------------------------------

    normal = solver.eigenvectors().col(0);

    const double norm = normal.norm();

    if (!normal.allFinite() || norm < 1e-12) {
        return false;
    }

    normal /= norm;

    // --------------------------------------------------
    // 7. Validate fitted plane.
    // --------------------------------------------------

    for (const auto& neighbor : neighbors) {

        const double deviation = std::abs(
            normal.dot(neighbor.point - center)
        );

        if (deviation > config.plane_max_deviation) {
            return false;
        }
    }

    return true;
}

} // anonymous namespace


// ==================================================
// 2. Standard Correspondence Search Constructor
// ==================================================

CorrespondenceSearch::CorrespondenceSearch(
    const PointCloud& target
)
    : target_search_(target)
{
}


// ==================================================
// 3. Standard Correspondence Search
// ==================================================

std::vector<Correspondence> CorrespondenceSearch::find(
    const PointCloud& source,
    const Eigen::Matrix3d& R,
    const Eigen::Vector3d& t,
    double max_distance
) const
{
    // Validate transformation.
    if (!R.allFinite() || !t.allFinite()) {

        throw std::invalid_argument(
            "Transformation contains invalid values"
        );
    }

    // Validate maximum correspondence distance.
    if (max_distance < 0.0 ||
        !std::isfinite(max_distance)) {

        throw std::invalid_argument(
            "Maximum correspondence distance must "
            "be finite and non-negative"
        );
    }

    std::vector<Correspondence> correspondences;

    correspondences.reserve(source.size());

    for (std::size_t i = 0; i < source.size(); ++i) {

        // Skip invalid source points.
        if (!source[i].xyz.allFinite()) {
            continue;
        }

        // Transform source into target coordinates.
        const Eigen::Vector3d transformed =
            R * source[i].xyz + t;

        if (!transformed.allFinite()) {
            continue;
        }

        // Find nearest target point.
        const auto result = target_search_.search(
            transformed,
            max_distance
        );

        if (!result.has_value()) {
            continue;
        }

        correspondences.push_back({
            i,
            result->index,
            result->squared_distance
        });
    }

    return correspondences;
}


// ==================================================
// 4. Plane Correspondence Search Constructor
// ==================================================

PlaneCorrespondenceSearch::PlaneCorrespondenceSearch(
    const LocalMap& map,
    const ScanToMapConfig& config
)
    : map_(map),
      config_(config)
{
}


// ==================================================
// 5. Optimized Cached Correspondence Search
// ==================================================

const std::vector<PlaneCorrespondence>&
PlaneCorrespondenceSearch::update(
    const PointCloud& source,
    const Eigen::Matrix3d& R,
    const Eigen::Vector3d& t,
    bool force_refresh
)
{
    // --------------------------------------------------
    // 1. Validate transformation.
    // --------------------------------------------------

    if (!R.allFinite() || !t.allFinite()) {

        throw std::invalid_argument(
            "Invalid plane correspondence transformation"
        );
    }

    // --------------------------------------------------
    // 2. Initialize correspondence cache.
    // --------------------------------------------------

    if (cache_.size() != source.size()) {

        cache_.assign(
            source.size(),
            PlaneCorrespondence{}
        );

        force_refresh = true;
    }

    // Precompute squared distance thresholds.
    const double refresh_distance_squared =
        config_.cache_refresh_distance *
        config_.cache_refresh_distance;

    const double max_distance_squared =
        config_.max_correspondence_distance *
        config_.max_correspondence_distance;

    // --------------------------------------------------
    // 3. Process each source point.
    // --------------------------------------------------

    for (std::size_t i = 0; i < source.size(); ++i) {

        auto& match = cache_[i];

        // Reject invalid source coordinates.
        if (!source[i].xyz.allFinite()) {

            match = PlaneCorrespondence{};

            continue;
        }

        // Transform source point into map frame.
        match.point = R * source[i].xyz + t;

        if (!match.point.allFinite()) {

            match = PlaneCorrespondence{};

            continue;
        }

        // --------------------------------------------------
        // 4. Check whether cache must be refreshed.
        // --------------------------------------------------

        if (!map_.mayHaveNeighbor(match.point, config_.max_correspondence_distance)) {
            match.queried = false;
            match.has_neighbor = false;
            match.valid = false;
            continue;
        }

        bool refresh =
            force_refresh ||
            !match.queried;

        // Refresh if source point moved significantly
        // from the position where the plane was fitted.
        if (!refresh) {

            const double displacement_squared =
                (match.point - match.anchor).squaredNorm();

            if (displacement_squared >
                refresh_distance_squared) {

                refresh = true;
            }
        }

        // Refresh if previous nearest neighbor is
        // outside the valid correspondence distance.
        if (!refresh && match.has_neighbor) {

            const double distance_squared =
                (match.point - match.nearest).squaredNorm();

            if (distance_squared >
                max_distance_squared) {

                refresh = true;
            }
        }

        // --------------------------------------------------
        // 5. Reuse cached plane.
        // --------------------------------------------------

        if (!refresh) {
            continue;
        }

        // --------------------------------------------------
        // 6. Reset correspondence before new search.
        // --------------------------------------------------

        match.queried = true;
        match.has_neighbor = false;
        match.valid = false;

        match.anchor = match.point;

        // --------------------------------------------------
        // 7. Query existing iKD-Tree.
        // --------------------------------------------------

        const auto neighbors = map_.nearestKSearch(
            match.point,
            config_.normal_neighbors,
            config_.plane_search_radius
        );

        ++query_count_;

        if (neighbors.empty()) {
            continue;
        }

        // --------------------------------------------------
        // 8. Find nearest map point.
        // --------------------------------------------------

        // iKD-Tree returns its neighbors in increasing squared distance.
        const auto& nearest = neighbors.front();

        // Validate nearest point.
        if (!nearest.point.allFinite()) {
            continue;
        }

        // --------------------------------------------------
        // 9. Validate correspondence distance.
        // --------------------------------------------------

        const double distance_squared =
            (match.point - nearest.point).squaredNorm();

        if (distance_squared > max_distance_squared) {
            continue;
        }

        match.nearest = nearest.point;
        match.has_neighbor = true;

        // --------------------------------------------------
        // 10. Fit local plane and estimate normal.
        // --------------------------------------------------

        match.valid = fitPlane(
            neighbors,
            config_,
            match.center,
            match.normal
        );
    }

    return cache_;
}


// ==================================================
// 6. Performance Diagnostics
// ==================================================

std::size_t PlaneCorrespondenceSearch::queryCount() const
{
    return query_count_;
}

} // namespace lio
