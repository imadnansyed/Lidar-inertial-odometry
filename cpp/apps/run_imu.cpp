#include "lio/initialization/static_initialization.hpp"
#include "lio/common/config.hpp"
#include "lio/imu/imu_noise_model.hpp"
#include "lio/io/imu_csv_reader.hpp"
#include "lio/preprocessing/imu_validation.hpp"
#include "lio/odometry/imu_propagation.hpp"
#include "lio/odometry/trajectory.hpp"

#include <cstdlib>
#include <filesystem>
#include <iomanip>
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

    const lio::ImuNoiseModel noise_model(config.imu_noise);
    if (config.imu.frequency > 0.0) {
        const double dt = 1.0 / config.imu.frequency;
        std::cout << "Noise standard deviations at " << config.imu.frequency << " Hz\n"
                  << "Accelerometer: " << noise_model.accelNoiseStd(dt) << " m/s^2\n"
                  << "Gyroscope: " << noise_model.gyroNoiseStd(dt) << " rad/s\n";
    }
    const auto initial = lio::ImuStaticInit(config).initialize(readings);
    auto state = initial.state;
    std::cout << "Initialization samples: " << initial.last_index + 1 << '\n'
              << "State time (ns): " << state.timestamp_ns << '\n'
              << "Gyro bias (rad/s): " << state.gyro_bias.transpose() << '\n'
              << "Accel bias (m/s^2): " << state.accel_bias.transpose() << '\n'
              << "T_WI:\n" << state.T_WI.matrix() << '\n'
              << "P0 diagonal: " << initial.P0.diagonal().transpose() << '\n';
    // Stage 5. Keep the last stationary sample as the first endpoint.
    auto P = initial.P0;
    const auto Qc = noise_model.Qc();
    lio::Trajectory trajectory;
    trajectory.addPose(state.timestamp_ns, state.T_WI);
    for (std::size_t i = initial.last_index + 1; i < readings.size(); ++i) {
        const auto& a = readings[i - 1];
        const auto& b = readings[i];
        const auto status = validator.validate(b, &a);
        if (status != lio::ImuStatus::Valid) {
            std::cerr << "Prediction stopped before " << b.timestamp_ns << " ns: "
                      << (status == lio::ImuStatus::TimeGap ? "time gap" : "invalid IMU sample")
                      << '\n';
            return EXIT_FAILURE;
        }
        lio::propagateImu(state, P, a, b, Qc);
        trajectory.addPose(state.timestamp_ns, state.T_WI);
    }
    std::cout << std::setprecision(12)
              << "Predicted intervals: " << trajectory.size() - 1 << '\n'
              << "Final time (ns): " << state.timestamp_ns << '\n'
              << "Final T_WI:\n" << state.T_WI.matrix() << '\n'
              << "Velocity (m/s): " << state.velocity.transpose() << '\n'
              << "P diagonal: " << P.diagonal().transpose() << '\n'
              << "Cov(position X, accel bias X): " << P(3, 12) << '\n';
    return EXIT_SUCCESS;
}
catch (const std::exception& error)
{
    std::cerr << "IMU processing failed: " << error.what() << '\n';
    return EXIT_FAILURE;
}
