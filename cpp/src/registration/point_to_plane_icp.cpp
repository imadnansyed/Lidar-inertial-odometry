
#include "lio/registration/point_to_plane_icp.hpp"
#include "lio/registration/correspondence.hpp"
#include "lio/registration/nearest_neighbor.hpp"
#include "lio/mapping/local_map.hpp"
#include "lio/preprocessing/voxel_filter.hpp"

#include <Eigen/Eigenvalues>
#include <Eigen/Cholesky>
#include <Eigen/Geometry>

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <vector>

namespace lio {

namespace {

using Matrix6d = Eigen::Matrix<double, 6, 6>;
using Vector6d = Eigen::Matrix<double, 6, 1>;

// ==================================================
// 1. Rotation Vector to Rotation Matrix
// ==================================================

Eigen::Matrix3d rotationIncrement(
    const Eigen::Vector3d& omega
)
{
    const double angle = omega.norm();

    if (angle < 1e-12) {
        return Eigen::Matrix3d::Identity();
    }

    return Eigen::AngleAxisd(
        angle,
        omega / angle
    ).toRotationMatrix();
}


// ==================================================
// 2. Standalone Normal Estimation
// ==================================================

std::vector<Eigen::Vector3d> estimateNormals(
    const PointCloud& cloud,
    const NearestNeighbor& search,
    std::size_t k
)
{
    std::vector<Eigen::Vector3d> normals(
        cloud.size()
    );

    for (std::size_t i = 0; i < cloud.size(); ++i) {

        const auto neighbors =
            search.searchK(cloud[i].xyz, k);

        if (neighbors.size() < 3) {
            throw std::runtime_error(
                "Insufficient neighbors for normal estimation"
            );
        }

        Eigen::Vector3d centroid =
            Eigen::Vector3d::Zero();

        for (const auto& neighbor : neighbors) {
            centroid += cloud[neighbor.index].xyz;
        }

        centroid /=
            static_cast<double>(neighbors.size());

        Eigen::Matrix3d covariance =
            Eigen::Matrix3d::Zero();

        for (const auto& neighbor : neighbors) {

            const Eigen::Vector3d d =
                cloud[neighbor.index].xyz - centroid;

            covariance.noalias() +=
                d * d.transpose();
        }

        Eigen::SelfAdjointEigenSolver<
            Eigen::Matrix3d
        > solver;

        solver.computeDirect(
            covariance,
            Eigen::ComputeEigenvectors
        );

        if (solver.info() != Eigen::Success) {

            throw std::runtime_error(
                "Normal estimation failed"
            );
        }

        Eigen::Vector3d normal =
            solver.eigenvectors().col(0);

        if (!normal.allFinite() ||
            normal.norm() < 1e-12) {

            throw std::runtime_error(
                "Invalid surface normal"
            );
        }

        normals[i] = normal.normalized();
    }

    return normals;
}

} // anonymous namespace


// ==================================================
// 3. Original Standalone Point-to-Plane ICP
// ==================================================

PointToPlaneResult PointToPlaneICP::align(
    const PointCloud& source,
    const PointCloud& target,
    double max_correspondence_distance,
    std::size_t max_iterations,
    double tolerance,
    std::size_t normal_neighbors
) const
{
    if (source.size() < 3 ||
        target.size() < 3) {

        throw std::invalid_argument(
            "Point clouds require at least three points"
        );
    }

    if (!std::isfinite(max_correspondence_distance) ||
        max_correspondence_distance <= 0.0 ||
        max_iterations == 0 ||
        !std::isfinite(tolerance) ||
        tolerance <= 0.0 ||
        normal_neighbors < 3) {

        throw std::invalid_argument(
            "Invalid point-to-plane ICP settings"
        );
    }

    NearestNeighbor target_search(target);

    const auto normals = estimateNormals(
        target,
        target_search,
        normal_neighbors
    );

    CorrespondenceSearch correspondence_search(
        target
    );

    PointToPlaneResult result;

    for (std::size_t iteration = 0;
         iteration < max_iterations;
         ++iteration) {

        const auto correspondences =
            correspondence_search.find(
                source,
                result.R,
                result.t,
                max_correspondence_distance
            );

        if (correspondences.size() < 6) {

            throw std::runtime_error(
                "Insufficient point-to-plane correspondences"
            );
        }

        Matrix6d H = Matrix6d::Zero();
        Vector6d g = Vector6d::Zero();

        double squared_error = 0.0;

        for (const auto& c : correspondences) {

            const Eigen::Vector3d p =
                result.R *
                source[c.source_index].xyz +
                result.t;

            const Eigen::Vector3d& q =
                target[c.target_index].xyz;

            const Eigen::Vector3d& n =
                normals[c.target_index];

            const double residual =
                n.dot(p - q);

            Vector6d J;

            J.head<3>() = p.cross(n);
            J.tail<3>() = n;

            H.noalias() += J * J.transpose();
            g.noalias() += J * residual;

            squared_error += residual * residual;
        }

        Eigen::LDLT<Matrix6d> solver(H);

        if (solver.info() != Eigen::Success) {

            throw std::runtime_error(
                "ICP decomposition failed"
            );
        }

        const Vector6d delta =
            solver.solve(-g);

        if (solver.info() != Eigen::Success ||
            !delta.allFinite()) {

            throw std::runtime_error(
                "Point-to-plane optimization failed"
            );
        }

        const Eigen::Vector3d omega =
            delta.head<3>();

        const Eigen::Vector3d delta_t =
            delta.tail<3>();

        const Eigen::Matrix3d delta_R =
            rotationIncrement(omega);

        // World-origin perturbation.
        result.R = delta_R * result.R;
        result.t = delta_R * result.t + delta_t;

        result.rmse = std::sqrt(
            squared_error /
            static_cast<double>(
                correspondences.size()
            )
        );

        result.iterations = iteration + 1;

        result.num_correspondences =
            correspondences.size();

        if (omega.norm() < tolerance &&
            delta_t.norm() < tolerance) {

            result.converged = true;
            break;
        }
    }

    // Evaluate residuals at the final pose.
    const auto final_matches =
        correspondence_search.find(
            source,
            result.R,
            result.t,
            max_correspondence_distance
        );

    if (final_matches.size() < 6) {
        throw std::runtime_error(
            "Insufficient final correspondences"
        );
    }

    double squared_error = 0.0;

    for (const auto& c : final_matches) {

        const Eigen::Vector3d p =
            result.R * source[c.source_index].xyz +
            result.t;

        const double residual =
            normals[c.target_index].dot(
                p - target[c.target_index].xyz
            );

        squared_error += residual * residual;
    }

    result.num_correspondences =
        final_matches.size();

    result.rmse = std::sqrt(
        squared_error /
        static_cast<double>(final_matches.size())
    );

    return result;
}


// ==================================================
// 4. OPTIMIZED Scan-to-Map Point-to-Plane ICP
// ==================================================

ScanToMapResult PointToPlaneICP::align(
    const PointCloud& source,
    const LocalMap& map,
    const ScanToMapConfig& config,
    const Eigen::Matrix3d& initial_R,
    const Eigen::Vector3d& initial_t
) const
{
    validateScanToMapConfig(config);

    ScanToMapResult result;

    result.R = initial_R;
    result.t = initial_t;

    // --------------------------------------------------
    // 1. Validate input.
    // --------------------------------------------------

    if (!initial_R.allFinite() ||
        !initial_t.allFinite()) {

        throw std::invalid_argument(
            "Invalid initial ICP pose"
        );
    }

    if (source.size() <
            config.min_correspondences ||
        map.size() < 5) {

        return result;
    }

    // --------------------------------------------------
    // 2. Create correspondence cache once per scan.
    // --------------------------------------------------

    PlaneCorrespondenceSearch search(
        map,
        config
    );

    PointCloud sampled_source;
    if (config.source_voxel_size > 0.0) {
        sampled_source = VoxelFilter(config.source_voxel_size).filter(source);
    }
    const auto& optimization_source = sampled_source.size() >= config.min_correspondences
        ? sampled_source : source;
    result.optimization_points = optimization_source.size();

    bool force_next_refresh = false;

    // --------------------------------------------------
    // 3. ICP optimization loop.
    // --------------------------------------------------

    for (std::size_t iteration = 0;
         iteration < config.max_iterations;
         ++iteration) {

        const bool force_refresh =
            force_next_refresh ||
            iteration %
                config.cache_refresh_interval == 0;

        force_next_refresh = false;

        // ----------------------------------------------
        // 4. Update cached plane correspondences.
        // ----------------------------------------------

        const auto& matches = search.update(
            optimization_source,
            result.R,
            result.t,
            force_refresh
        );

        result.neighbor_queries =
            search.queryCount();

        result.iterations = iteration + 1;

        // ----------------------------------------------
        // 5. Initialize normal equations.
        // ----------------------------------------------

        Matrix6d H = Matrix6d::Zero();

        Vector6d g = Vector6d::Zero();

        std::size_t valid_count = 0;
        std::size_t nearest_count = 0;

        // ----------------------------------------------
        // 6. Accumulate residuals and Jacobians.
        // ----------------------------------------------

        for (const auto& match : matches) {

            if (match.has_neighbor) {
                ++nearest_count;
            }

            if (!match.valid) {
                continue;
            }

            const Eigen::Vector3d& p =
                match.point;

            const Eigen::Vector3d& n =
                match.normal;

            // Point-to-plane residual.
            const double residual =
                n.dot(p - match.center);

            // Sensor-origin rotation perturbation.
            const Eigen::Vector3d rotated =
                p - result.t;

            Vector6d J;

            // Avoid explicit skew-symmetric matrix.
            J.head<3>() = rotated.cross(n);

            J.tail<3>() = n;

            H.noalias() += J * J.transpose();

            g.noalias() += J * residual;

            ++valid_count;
        }

        result.num_correspondences =
            nearest_count;

        result.num_plane_correspondences =
            valid_count;

        // ----------------------------------------------
        // 7. Check valid correspondence count.
        // ----------------------------------------------

        if (valid_count <
            config.min_correspondences) {

            return result;
        }

        if (!H.allFinite() ||
            !g.allFinite()) {

            return result;
        }

        // ----------------------------------------------
        // 8. Solve normal equations.
        // ----------------------------------------------

        Eigen::LDLT<Matrix6d> solver(H);

        if (solver.info() != Eigen::Success ||
            !solver.isPositive()) {

            return result;
        }

        // Basic numerical degeneracy detection.
        const Vector6d pivots =
            solver.vectorD();

        if (!pivots.allFinite()) {
            return result;
        }

        const double largest_pivot =
            pivots.maxCoeff();

        if (largest_pivot <= 0.0 ||
            pivots.minCoeff() <=
                largest_pivot * 1e-10) {

            return result;
        }

        const Vector6d delta =
            solver.solve(-g);

        if (solver.info() != Eigen::Success ||
            !delta.allFinite()) {

            return result;
        }

        // ----------------------------------------------
        // 9. Extract rotation and translation update.
        // ----------------------------------------------

        const Eigen::Vector3d omega =
            delta.head<3>();

        const Eigen::Vector3d delta_t =
            delta.tail<3>();

        const double rotation_change =
            omega.norm();

        const double translation_change =
            delta_t.norm();

        if (!std::isfinite(rotation_change) ||
            !std::isfinite(translation_change)) {

            return result;
        }

        // ----------------------------------------------
        // 10. Update pose.
        // ----------------------------------------------

        const Eigen::Matrix3d delta_R =
            rotationIncrement(omega);

        result.R = delta_R * result.R;

        // Translation is updated independently because
        // the Jacobian rotates around the sensor origin.
        result.t += delta_t;

        if (!result.R.allFinite() ||
            !result.t.allFinite()) {

            return result;
        }

        // ----------------------------------------------
        // 11. Check convergence.
        // ----------------------------------------------

        const bool small_update =
            rotation_change <
                config.rotation_epsilon &&
            translation_change <
                config.translation_epsilon;

        if (small_update) {

            if (force_refresh) {

                result.converged = true;

                break;
            }

            // Confirm convergence using fresh matches.
            force_next_refresh = true;
        }
    }

    // --------------------------------------------------
    // 12. Refresh correspondences at final pose.
    // --------------------------------------------------

    const auto& final_matches = search.update(
        source,
        result.R,
        result.t,
        true
    );

    result.neighbor_queries =
        search.queryCount();

    double euclidean_squared_error = 0.0;

    double plane_squared_error = 0.0;

    std::size_t nearest_count = 0;

    std::size_t plane_count = 0;

    // --------------------------------------------------
    // 13. Calculate final registration quality.
    // --------------------------------------------------

    for (const auto& match : final_matches) {

        if (match.has_neighbor) {

            euclidean_squared_error +=
                (match.point -
                 match.nearest).squaredNorm();

            ++nearest_count;
        }

        if (match.valid) {

            const double residual =
                match.normal.dot(
                    match.point -
                    match.center
                );

            plane_squared_error +=
                residual * residual;

            ++plane_count;
        }
    }

    result.num_correspondences =
        nearest_count;

    result.num_plane_correspondences =
        plane_count;

    // --------------------------------------------------
    // 14. Validate final correspondence counts.
    // --------------------------------------------------

    if (nearest_count <
            config.min_correspondences ||
        plane_count <
            config.min_correspondences) {

        result.converged = false;

        return result;
    }

    // --------------------------------------------------
    // 15. Calculate Euclidean and plane error.
    // --------------------------------------------------

    result.fitness =
        euclidean_squared_error /
        static_cast<double>(nearest_count);

    result.plane_rmse = std::sqrt(
        plane_squared_error /
        static_cast<double>(plane_count)
    );

    // --------------------------------------------------
    // 16. Determine registration success.
    // --------------------------------------------------

    result.success =
        std::isfinite(result.fitness) &&
        std::isfinite(result.plane_rmse);

    result.converged =
        result.success && result.converged;

    return result;
}

} // namespace lio
