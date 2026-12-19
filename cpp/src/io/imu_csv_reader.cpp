#include "lio/io/imu_csv_reader.hpp"

#include <algorithm>
#include <charconv>
#include <cmath>
#include <fstream>
#include <limits>
#include <stdexcept>
#include <string>
#include <string_view>

namespace lio {
namespace {

constexpr int64_t ns_per_us = 1000;
constexpr int64_t max_timestamp_us = std::numeric_limits<int64_t>::max() / ns_per_us;
constexpr int64_t invalid_relative_timestamp = std::numeric_limits<int32_t>::max();

struct AccelReading {
    int64_t timestamp_us;
    Eigen::Vector3d specific_force;
};

std::vector<std::string_view> splitRow(std::string_view row)
{
    if (!row.empty() && row.back() == '\r') {
        row.remove_suffix(1);
    }
    std::vector<std::string_view> fields;
    for (auto pos = row.find(','); pos != row.npos; pos = row.find(',')) {
        fields.push_back(row.substr(0, pos));
        row.remove_prefix(pos + 1);
    }
    fields.push_back(row);
    return fields;
}

std::size_t column(const std::vector<std::string_view>& header, std::string_view name)
{
    const auto it = std::find(header.begin(), header.end(), name);
    if (it == header.end()) {
        throw std::runtime_error("Missing sensor_combined column: " + std::string(name));
    }
    return static_cast<std::size_t>(it - header.begin());
}

template <typename T>
T number(std::string_view field)
{
    T value{};
    const char* end = field.data() + field.size();
    const auto parsed = std::from_chars(field.data(), end, value);
    if (parsed.ec != std::errc{} || parsed.ptr != end || !std::isfinite(value)) {
        throw std::runtime_error("Invalid numeric field: " + std::string(field));
    }
    return value;
}

} // namespace

std::vector<ImuSample> readPx4ImuCsv(std::istream& csv, std::string_view frame)
{
    if (frame != "FRD" && frame != "FLU") {
        throw std::invalid_argument("IMU output frame must be FRD or FLU");
    }
    const double yz_sign = frame == "FLU" ? -1.0 : 1.0;

    std::string line;
    if (!std::getline(csv, line)) {
        throw std::runtime_error("Empty sensor_combined CSV");
    }
    const auto header = splitRow(line);
    const auto time = column(header, "timestamp");
    const auto gx = column(header, "gyro_rad[0]");
    const auto gy = column(header, "gyro_rad[1]");
    const auto gz = column(header, "gyro_rad[2]");
    const auto ax = column(header, "accelerometer_m_s2[0]");
    const auto ay = column(header, "accelerometer_m_s2[1]");
    const auto az = column(header, "accelerometer_m_s2[2]");
    const auto offset_column = std::find(header.begin(), header.end(), "accelerometer_timestamp_relative");
    const auto accel_offset = static_cast<std::size_t>(offset_column - header.begin());
    const auto column_count = header.size();

    std::vector<ImuSample> gyro_samples;
    std::vector<AccelReading> accel_samples;
    std::size_t line_number = 1;
    while (std::getline(csv, line)) {
        ++line_number;
        if (line.empty() || line == "\r") {
            continue;
        }
        try {
            const auto row = splitRow(line);
            if (row.size() != column_count) {
                throw std::runtime_error("Wrong number of CSV columns");
            }
            const auto timestamp_us = number<int64_t>(row[time]);
            if (timestamp_us < 0 || timestamp_us > max_timestamp_us) {
                throw std::runtime_error("Gyro timestamp outside the nanosecond range");
            }

            // PX4 body axes are forward-right-down. Flip Y and Z into FLU.
            ImuSample sample;
            sample.timestamp_ns = timestamp_us * ns_per_us;
            sample.angular_velocity = {number<double>(row[gx]),
                                       yz_sign * number<double>(row[gy]), yz_sign * number<double>(row[gz])};
            if (!gyro_samples.empty() && sample.timestamp_ns <= gyro_samples.back().timestamp_ns) {
                throw std::runtime_error("Gyro timestamps must be strictly increasing");
            }
            gyro_samples.push_back(sample);

            const auto offset_us = accel_offset < column_count ? number<int32_t>(row[accel_offset]) : 0;
            if (offset_us == invalid_relative_timestamp) {
                continue;
            }
            const auto accel_time = timestamp_us + offset_us;
            if (accel_time < 0 || accel_time > max_timestamp_us) {
                throw std::runtime_error("Accelerometer timestamp outside the nanosecond range");
            }
            if (!accel_samples.empty() && accel_time < accel_samples.back().timestamp_us) {
                throw std::runtime_error("Accelerometer timestamps must be ordered");
            }
            const Eigen::Vector3d force(number<double>(row[ax]),
                                        yz_sign * number<double>(row[ay]), yz_sign * number<double>(row[az]));
            if (!accel_samples.empty() && accel_time == accel_samples.back().timestamp_us) {
                accel_samples.back().specific_force = force;
            } else {
                accel_samples.push_back({accel_time, force});
            }
        } catch (const std::runtime_error& error) {
            throw std::runtime_error("IMU CSV line " + std::to_string(line_number) + ": " + error.what());
        }
    }
    if (!csv.eof()) {
        throw std::runtime_error("Failed while reading sensor_combined CSV");
    }
    if (accel_samples.empty()) {
        throw std::runtime_error("No valid accelerometer readings in sensor_combined CSV");
    }

    // Align specific force to the gyro timestamps without extrapolating at either end.
    std::vector<ImuSample> samples;
    samples.reserve(gyro_samples.size());
    auto upper = accel_samples.begin();
    for (auto sample : gyro_samples) {
        const auto time_us = sample.timestamp_ns / ns_per_us;
        if (time_us < accel_samples.front().timestamp_us) {
            continue;
        }
        while (upper != accel_samples.end() && upper->timestamp_us < time_us) {
            ++upper;
        }
        if (upper == accel_samples.end()) {
            break;
        }
        if (upper->timestamp_us == time_us) {
            sample.acceleration = upper->specific_force;
        } else {
            const auto& lower = *(upper - 1);
            const double fraction = static_cast<double>(time_us - lower.timestamp_us) /
                static_cast<double>(upper->timestamp_us - lower.timestamp_us);
            sample.acceleration = (1.0 - fraction) * lower.specific_force + fraction * upper->specific_force;
        }
        samples.push_back(sample);
    }
    if (samples.empty()) {
        throw std::runtime_error("Gyro and accelerometer timestamps do not overlap");
    }
    return samples;
}

std::vector<ImuSample> IMUReader::readPx4ImuCsv(const std::string& path, std::string_view frame) const
{
    std::ifstream csv(path);
    if (!csv) {
        throw std::runtime_error("Cannot open IMU CSV: " + path);
    }
    return lio::readPx4ImuCsv(csv, frame);
}

} // namespace lio
