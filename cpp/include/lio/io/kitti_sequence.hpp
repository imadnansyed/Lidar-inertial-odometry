#pragma once

#include <cstddef>
#include <filesystem>
#include <vector>

#include "../include/lio/common/types.hpp"

namespace lio {

class KittiSequence {
public:
    explicit KittiSequence(
        const std::filesystem::path& sequence_path,
        double frequency = 10.0
    );

    void load();

    std::size_t size() const;

    const LidarScan& getScan(std::size_t index) const;

    const std::vector<LidarScan>& scans() const;

private:
    std::filesystem::path sequence_path_;
    double frequency_;
    std::vector<LidarScan> scans_;
};

} // namespace lio