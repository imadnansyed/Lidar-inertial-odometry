#pragma once

#include "lio/common/types.hpp"

#include <iosfwd>
#include <vector>

namespace lio {

// Read pyulog's sensor_combined CSV in timestamp order. Output is in
// nanoseconds, rad/s and m/s^2, with forward-left-up body axes.
std::vector<ImuSample> readPx4ImuCsv(std::istream& csv);

} // namespace lio
