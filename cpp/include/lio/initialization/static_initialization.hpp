#pragma once

#include "lio/common/config.hpp"
#include "lio/common/navigationState.hpp"
#include "lio/common/types.hpp"

#include <vector>

namespace lio {

using ImuCovariance = Eigen::Matrix<double, 15, 15>;

struct StaticInitResult {
    NavigationState state;
    // Error order: orientation, position, velocity, gyro bias, accel bias.
    ImuCovariance P0 = ImuCovariance::Zero();
    ImuStatistics statistics;
    std::size_t last_index = 0;
};

class ImuStaticInit {
public:
    explicit ImuStaticInit(const LioConfig& config);

    bool isStatic(const ImuStatistics& stats) const;

    // Start at rest. Only the initial window is consumed. A bad window
    // throws so that a later quiet part of a flight cannot set zero velocity.
    StaticInitResult initialize(const std::vector<ImuSample>& samples) const;

private:
    LioConfig config_;
};

} // namespace lio
