#include <iostream>
#include <fstream>
#include <cassert>
#include <filesystem>
#include <stdexcept>
#include <string>

#include "../include/lio/io/kitti_sequence.hpp"

int main()
{
    using namespace lio;

    const auto root =
        std::filesystem::temp_directory_path()
        / "test_kitti_sequence";

    const auto velodyne = root / "velodyne";

    std::filesystem::create_directories(velodyne);

    // Create timestamps
    {
        std::ofstream file(root / "times.txt");

        file << "2011-09-26 13:02:45.000000001\n";
        file << "2011-09-26 13:02:45.100000001\n";
    }

    // Create two dummy scans
    float scan_data[] = {
        1.0f, 2.0f, 3.0f, 0.5f
    };

    for (int i = 0; i < 2; ++i) {

        std::string filename =
            (i == 0) ? "000000.bin" : "000001.bin";

        std::ofstream file(
            velodyne / filename,
            std::ios::binary
        );

        file.write(
            reinterpret_cast<const char*>(scan_data),
            sizeof(scan_data)
        );
    }

    // Load sequence
    KittiSequence sequence(root);

    sequence.load();

    assert(sequence.size() == 2);

    assert(sequence.getScan(0).points.size() == 1);
    assert(sequence.getScan(0).timestamp_ns == 1'317'042'165'000'000'001LL);
    assert(sequence.getScan(1).points.size() == 1);

    assert(
        sequence.getScan(1).timestamp_ns -
        sequence.getScan(0).timestamp_ns
        == 100000000LL
    );

    // The flat scan layout used by lo_app also accepts elapsed seconds.
    std::filesystem::rename(velodyne / "000000.bin", root / "000000.bin");
    std::filesystem::rename(velodyne / "000001.bin", root / "000001.bin");
    {
        std::ofstream file(root / "times.txt");
        file << "0.000000000\n0.104321987\n";
    }
    sequence.load();
    assert(sequence.getScan(0).timestamp_ns == 0);
    assert(sequence.getScan(1).timestamp_ns == 104'321'987);

    {
        std::ofstream file(root / "times.txt");
        file << "0.1\n0.1\n";
    }
    bool rejected_non_increasing_timestamps = false;
    try {
        sequence.load();
    } catch (const std::runtime_error& error) {
        rejected_non_increasing_timestamps =
            std::string(error.what()).find("strictly increasing") != std::string::npos;
    }
    assert(rejected_non_increasing_timestamps);

    std::filesystem::remove(root / "times.txt");
    sequence.load();
    assert(sequence.getScan(0).timestamp_ns == 0);
    assert(sequence.getScan(1).timestamp_ns == 100'000'000);

    KittiSequence faster_sequence(root, 20.0);
    faster_sequence.load();
    if (faster_sequence.getScan(1).timestamp_ns != 50'000'000) {
        throw std::runtime_error("Fallback scan timestamps must use the configured frequency");
    }

    std::filesystem::remove_all(root);

    std::cout << "All KITTI sequence tests passed!\n";

    return 0;
}
