#pragma once

#include "lio/common/navigationState.hpp"
#include "lio/common/types.hpp"

namespace lio {

// Advance from previous.timestamp_ns to current.timestamp_ns using the pair
// of body-frame gyroscope and specific-force readings.
void propagateImu(NavigationState& state, const ImuSample& previous, const ImuSample& current);

} // namespace lio
