#include <iostream>
#include <fstream>
#include <cassert>
#include <filesystem>
#include <stdexcept>
#include <string>

#include "../include/lio/io/timestamp_reader.hpp"

int main()
{
    using namespace lio;

    const auto file_path =
        std::filesystem::temp_directory_path()
        / "test_timestamps.txt";

    // Generate sample timestamp file
    {
        std::ofstream file(file_path);

        file << "2011-09-26 13:02:45.000000000\n";
        file << "2011-09-26 13:02:45.100000000\n";
        file << "2011-09-26 13:02:45.200000000\n";
    }

    TimestampReader reader;

    const auto timestamps =
        reader.readTimestamps(file_path);

    assert(timestamps.size() == 3);

    // Each scan should be separated by 100 ms
    assert(timestamps[1] - timestamps[0] == 100000000LL);
    assert(timestamps[2] - timestamps[1] == 100000000LL);

    {
        std::ofstream file(file_path);
        file << " 0.000000e+00 \n";
        file << "1.037940e-01\n";
        file << "2.0e-1\n";
    }
    const auto elapsed = reader.readTimestamps(file_path);
    assert(elapsed.size() == 3);
    assert(elapsed[0] == 0);
    assert(elapsed[1] == 103'794'000);
    assert(elapsed[2] == 200'000'000);

    {
        std::ofstream file(file_path);
        file << "0.1s\n";
    }
    bool reported_invalid_timestamp_line = false;
    try {
        reader.readTimestamps(file_path);
    } catch (const std::runtime_error& error) {
        reported_invalid_timestamp_line =
            std::string(error.what()).find(":1:") != std::string::npos;
    }
    assert(reported_invalid_timestamp_line);

    std::filesystem::remove(file_path);

    std::cout << "All timestamp reader tests passed!\n";

    return 0;
}