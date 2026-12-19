#include "lio/common/config.hpp"
#include "lio/imu/imu_noise_model.hpp"
#include "lio/io/imu_csv_reader.hpp"
#include "lio/preprocessing/imu_validation.hpp"

#include <cstdlib>
#include <filesystem>
#include <iostream>
#include <stdexcept>

int main(int argc, char* argv[])
try
{
    if (argc > 3) {
        std::cerr << "Usage: run_imu [config.yaml] [sensor_combined.csv]\n";
        return EXIT_FAILURE;
    }

    const std::filesystem::path default_config(LIO_DEFAULT_CONFIG_PATH);
    const auto config = lio::LioConfig::load(argc > 1 ? argv[1] : default_config.string());
    const auto default_csv = default_config.parent_path().parent_path() /
        "data/imu/sample_sensor_combined_0.csv";
    const auto readings = lio::IMUReader{}.readPx4ImuCsv(
        argc > 2 ? argv[2] : default_csv.string(), config.imu.frame
    );

    lio::ImuValidator validator(config.imu_validation);
    const lio::ImuSample* previous = nullptr;
    std::size_t accepted = 0;
    std::size_t gaps = 0;
    for (const auto& current : readings) {
        const auto status = validator.validate(current, previous);
        if (status == lio::ImuStatus::Valid || status == lio::ImuStatus::TimeGap) {
            ++accepted;
            gaps += status == lio::ImuStatus::TimeGap;
            previous = &current;
        } else {
            std::cerr << "Invalid IMU measurement at timestamp " << current.timestamp_ns
                      << " with status " << static_cast<int>(status) << '\n';
        }
    }

    std::cout << "IMU frame: " << config.imu.frame << '\n'
              << "Accepted measurements: " << accepted << '/' << readings.size() << '\n'
              << "Timestamp gaps above " << config.imu_validation.max_dt << " s: " << gaps << '\n';

    if (config.imu.frequency > 0.0) {
        const lio::ImuNoiseModel noise_model(config.imu_noise);
        const double dt = 1.0 / config.imu.frequency;
        std::cout << "Noise standard deviations at " << config.imu.frequency << " Hz\n"
                  << "Accelerometer: " << noise_model.accelNoiseStd(dt) << " m/s^2\n"
                  << "Gyroscope: " << noise_model.gyroNoiseStd(dt) << " rad/s\n";
    }
    return accepted > 0 ? EXIT_SUCCESS : EXIT_FAILURE;
}
catch (const std::exception& error)
{
    std::cerr << "IMU processing failed: " << error.what() << '\n';
    return EXIT_FAILURE;
}
