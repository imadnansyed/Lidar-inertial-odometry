#include "../include/lio/io/kitti_sequence.hpp"
#include "../include/lio/io/kitti_reader.hpp"
#include "../include/lio/io/timestamp_reader.hpp"

#include <algorithm>
#include <stdexcept>
#include <string>
#include <vector>
#include <cstdint>

namespace lio {

KittiSequence::KittiSequence(
    const std::filesystem::path& sequence_path
)
    : sequence_path_(sequence_path)
{
}

void KittiSequence::load()
{
    const auto timestamp_path = sequence_path_ / "times.txt";

    if (!std::filesystem::is_directory(sequence_path_)) {
        throw std::runtime_error(
            "KITTI velodyne directory not found: " +
            sequence_path_.string()
        );
    }

    // 1. Discover all BIN scans.
    std::vector<std::filesystem::path> scan_files;

    const auto collect_scans = [&scan_files](const std::filesystem::path& directory) {
        for (const auto& entry : std::filesystem::directory_iterator(directory)) {
            if (entry.is_regular_file() && entry.path().extension() == ".bin") {
                scan_files.push_back(entry.path());
            }
        }
    };
    collect_scans(sequence_path_);
    const auto velodyne_path = sequence_path_ / "velodyne";
    if (scan_files.empty() && std::filesystem::is_directory(velodyne_path)) {
        collect_scans(velodyne_path);
    }

    // Sort scans by filename.
    std::sort(scan_files.begin(), scan_files.end());

    if (scan_files.empty()) {
        throw std::runtime_error("No Velodyne scans found.");
    }

    // 2. Load timestamps if available.
    std::vector<int64_t> timestamps;
    if (std::filesystem::exists(timestamp_path)) {
        TimestampReader timestamp_reader;
        timestamps = timestamp_reader.readTimestamps(timestamp_path);

        if (timestamps.size() != scan_files.size()) {
            throw std::runtime_error(
                timestamp_path.string() + ": found " +
                std::to_string(timestamps.size()) + " timestamps for " +
                std::to_string(scan_files.size()) + " Velodyne scans"
            );
        }

        for (std::size_t i = 1; i < timestamps.size(); ++i) {
            if (timestamps[i] <= timestamps[i - 1]) {
                throw std::runtime_error(
                    timestamp_path.string() +
                    ": timestamps must be strictly increasing at scan " +
                    scan_files[i].filename().string()
                );
            }
        }
    }

    // 3. Read scans.
    KittiReader lidar_reader;

    scans_.clear();
    scans_.reserve(scan_files.size());

    // KITTI scans are approximately 10 Hz.
    constexpr int64_t scan_interval_ns = 100000000;

    for (std::size_t i = 0; i < scan_files.size(); ++i) {

        const auto& scan_path = scan_files[i];

        const int64_t timestamp_ns =
            timestamps.empty()
                ? static_cast<int64_t>(i) * scan_interval_ns
                : timestamps[i];

        LidarScan scan = lidar_reader.readVelodyneScan(
            scan_path,
            timestamp_ns
        );

        scans_.push_back(std::move(scan));
    }
}

std::size_t KittiSequence::size() const
{
    return scans_.size();
}

const LidarScan& KittiSequence::getScan(
    std::size_t index
) const
{
    if (index >= scans_.size()) {
        throw std::out_of_range(
            "KITTI scan index out of range"
        );
    }

    return scans_[index];
}

const std::vector<LidarScan>& KittiSequence::scans() const
{
    return scans_;
}

} // namespace lio
