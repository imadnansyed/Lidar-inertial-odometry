#include "../include/lio/io/timestamp_reader.hpp"

#include <charconv>
#include <cmath>
#include <ctime>
#include <fstream>
#include <iomanip>
#include <limits>
#include <locale>
#include <sstream>
#include <stdexcept>
#include <string>
#include <string_view>

#ifdef _WIN32
#include <cstdlib>
#endif

namespace lio {
namespace {

constexpr int64_t nanoseconds_per_second = 1'000'000'000;

int64_t parseDigits(std::string_view digits)
{
    int64_t value = 0;
    const auto* end = digits.data() + digits.size();
    const auto result = std::from_chars(digits.data(), end, value);
    if (result.ec != std::errc{} || result.ptr != end || digits.front() == '-') {
        throw std::runtime_error("Invalid timestamp digits");
    }
    return value;
}

int64_t parseElapsedSeconds(const std::string& timestamp)
{
    std::istringstream stream(timestamp);
    stream.imbue(std::locale::classic());
    long double seconds = 0;
    stream >> seconds;
    if (stream.fail() || stream.peek() != std::char_traits<char>::eof() ||
        !std::isfinite(seconds) || seconds < 0) {
        throw std::runtime_error("Invalid elapsed timestamp: " + timestamp);
    }

    const auto nanoseconds = std::round(seconds * nanoseconds_per_second);
    if (nanoseconds >= std::ldexp(1.0L, std::numeric_limits<int64_t>::digits)) {
        throw std::runtime_error("Timestamp is outside the nanosecond range");
    }
    return static_cast<int64_t>(nanoseconds);
}

int64_t toNanoseconds(int64_t seconds, int64_t fraction)
{
    constexpr auto max = std::numeric_limits<int64_t>::max();
    constexpr auto min = std::numeric_limits<int64_t>::min();
    if (seconds > (max - fraction) / nanoseconds_per_second ||
        seconds < min / nanoseconds_per_second) {
        throw std::runtime_error("Timestamp is outside the nanosecond range");
    }
    return seconds * nanoseconds_per_second + fraction;
}

} // namespace

int64_t TimestampReader::parseTimestamp(
    const std::string& timestamp
) const
{
    // KITTI odometry times.txt stores elapsed seconds.
    if (timestamp.size() < 10 || timestamp[4] != '-' || timestamp[7] != '-') {
        return parseElapsedSeconds(timestamp);
    }

    std::tm time_info = {};
    std::string fractional_seconds;

    std::istringstream stream(timestamp);

    stream >> std::get_time(
        &time_info,
        "%Y-%m-%d %H:%M:%S"
    );

    if (stream.fail()) {
        throw std::runtime_error(
            "Invalid KITTI timestamp: " + timestamp
        );
    }

    stream >> fractional_seconds;

    if (fractional_seconds.size() != 10 ||
        fractional_seconds[0] != '.' ||
        stream.peek() != std::char_traits<char>::eof()) {
        throw std::runtime_error(
            "Invalid timestamp fractional part: " + timestamp
        );
    }

    // Convert calendar time to Unix time.
    // KITTI timestamps are UTC.
    #ifdef _WIN32
    const std::time_t seconds = _mkgmtime(&time_info);
    #else
        const std::time_t seconds = timegm(&time_info);
    #endif

    if (seconds == static_cast<std::time_t>(-1)) {
        throw std::runtime_error(
            "Failed to convert KITTI timestamp"
        );
    }

    return toNanoseconds(
        static_cast<int64_t>(seconds),
        parseDigits(std::string_view(fractional_seconds).substr(1))
    );
}

std::vector<int64_t> TimestampReader::readTimestamps(
    const std::filesystem::path& file_path
) const
{
    std::ifstream file(file_path);

    if (!file.is_open()) {
        throw std::runtime_error(
            "Cannot open timestamp file: " + file_path.string()
        );
    }

    std::vector<int64_t> timestamps;
    std::string line;

    std::size_t line_number = 0;
    while (std::getline(file, line)) {
        ++line_number;
        const auto first = line.find_first_not_of(" \t\r");
        if (first == std::string::npos) {
            continue;
        }

        const auto last = line.find_last_not_of(" \t\r");
        const auto timestamp = line.substr(first, last - first + 1);
        try {
            timestamps.push_back(parseTimestamp(timestamp));
        } catch (const std::runtime_error& error) {
            throw std::runtime_error(
                file_path.string() + ":" + std::to_string(line_number) +
                ": " + error.what()
            );
        }
    }

    if (timestamps.empty()) {
        throw std::runtime_error(
            "Timestamp file contains no timestamps: " + file_path.string()
        );
    }

    return timestamps;
}

} // namespace lio