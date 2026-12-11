
#pragma once

#include "nearest_neighbor.hpp"

#include <Eigen/Dense>
#include <cstddef>
#include <vector>

namespace lio {

// Forward declarations.
class LocalMap;
struct ScanToMapConfig;

// ==================================================
// 1. Standard Point-to-Point Correspondence
// ==================================================

struct Correspondence {
    std::size_t source_index;
    std::size_t target_index;
    double squared_distance;
};

// ==================================================
// 2. Standard Correspondence Search
// ==================================================

class CorrespondenceSearch {
public:
    explicit CorrespondenceSearch(
        const PointCloud& target
    );

    std::vector<Correspondence> find(
        const PointCloud& source,
        const Eigen::Matrix3d& R,
        const Eigen::Vector3d& t,
        double max_distance
    ) const;

private:
    NearestNeighbor target_search_;
};

// ==================================================
// 3. Point-to-Plane Correspondence
// ==================================================

struct PlaneCorrespondence {

    // Current source point transformed into map frame.
    Eigen::Vector3d point =
        Eigen::Vector3d::Zero();

    // Source position when the correspondence was created.
    Eigen::Vector3d anchor =
        Eigen::Vector3d::Zero();

    // Nearest point in the local map.
    Eigen::Vector3d nearest =
        Eigen::Vector3d::Zero();

    // Centroid of the fitted local plane.
    Eigen::Vector3d center =
        Eigen::Vector3d::Zero();

    // Unit surface normal.
    Eigen::Vector3d normal =
        Eigen::Vector3d::Zero();

    // Whether a neighbor search has been performed.
    bool queried = false;

    // Whether a valid nearest neighbor exists.
    bool has_neighbor = false;

    // Whether a valid local plane exists.
    bool valid = false;
};

// ==================================================
// 4. Optimized Plane Correspondence Search
// ==================================================

class PlaneCorrespondenceSearch {
public:
    PlaneCorrespondenceSearch(
        const LocalMap& map,
        const ScanToMapConfig& config
    );

    // Update or reuse cached correspondences.
    const std::vector<PlaneCorrespondence>& update(
        const PointCloud& source,
        const Eigen::Matrix3d& R,
        const Eigen::Vector3d& t,
        bool force_refresh = false
    );

    // Total number of iKD-Tree queries.
    std::size_t queryCount() const;

private:

    // Reference to the existing local map.
    const LocalMap& map_;

    // Registration configuration.
    const ScanToMapConfig& config_;

    // One cached correspondence per source point.
    std::vector<PlaneCorrespondence> cache_;

    // Performance diagnostic counter.
    std::size_t query_count_ = 0;
};

} // namespace lio
