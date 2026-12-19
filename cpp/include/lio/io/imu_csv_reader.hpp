#pragma once

#include "lio/common/types.hpp"

#include <iosfwd>
#include <string>
#include <string_view>
#include <vector>

namespace lio {

// PX4 timestamps are converted to nanoseconds. The output frame is FRD or FLU.
std::vector<ImuSample> readPx4ImuCsv(std::istream& csv, std::string_view frame = "FLU");

class IMUReader {
public:
    std::vector<ImuSample> readPx4ImuCsv(const std::string& path, std::string_view frame = "FRD") const;
};

} // namespace lio
