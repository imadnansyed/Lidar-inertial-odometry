#pragma once

#include "lio/common/navigationState.hpp"
#include "lio/common/types.hpp"

namespace lio {

// Advance from previous.timestamp_ns to current.timestamp_ns using the pair
// of body-frame gyroscope and specific-force readings.
void propagateImu(NavigationState& state, const ImuSample& previous, const ImuSample& current);

// Stages 5A + 5B. Pass consecutive, validated samples and the continuous
// noise matrix from ImuNoiseModel::Qc(). Both outputs advance together.
using ImuCovariance = Eigen::Matrix<double, 15, 15>;
void propagateImu(NavigationState& state, ImuCovariance& P,
                  const ImuSample& previous, const ImuSample& current,
                  const Eigen::Matrix<double, 12, 12>& Qc);

} // namespace lio
