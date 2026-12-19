#include "lio/io/imu_csv_reader.hpp"
#include "lio/preprocessing/imu_validation.hpp"

#include <iostream>
#include <sstream>
#include <stdexcept>

int main()
try
{
    const char* csv =
        "timestamp,gyro_rad[0],gyro_rad[1],gyro_rad[2],accelerometer_timestamp_relative,"
        "accelerometer_m_s2[0],accelerometer_m_s2[1],accelerometer_m_s2[2]\n"
        "1000,1,2,3,-500,0,0,-8\n"
        "2000,1,2,3,-500,2,4,-10\n"
        "3000,1,2,3,-500,4,8,-12\n";

    std::istringstream frd_input(csv);
    std::istringstream flu_input(csv);
    const auto frd = lio::readPx4ImuCsv(frd_input, "FRD");
    const auto flu = lio::readPx4ImuCsv(flu_input, "FLU");
    if (frd.size() != 2 || flu.size() != 2 || frd[0].timestamp_ns != 1'000'000 ||
        !frd[0].angular_velocity.isApprox(Eigen::Vector3d(1, 2, 3)) ||
        !frd[0].acceleration.isApprox(Eigen::Vector3d(1, 2, -9)) ||
        !flu[0].acceleration.isApprox(Eigen::Vector3d(1, -2, 9))) {
        throw std::runtime_error("Incorrect IMU timestamp, interpolation or frame conversion");
    }

    lio::ImuValidationConfig config;
    config.max_dt = 0.002;
    lio::ImuValidator validator(config);
    if (validator.validate(frd[1], &frd[0]) != lio::ImuStatus::Valid) {
        throw std::runtime_error("Valid sample interval was rejected");
    }
    config.max_dt = 0.0005;
    lio::ImuValidator stricter(config);
    if (stricter.validate(frd[1], &frd[0]) != lio::ImuStatus::TimeGap) {
        throw std::runtime_error("Configured IMU gap limit was ignored");
    }
    std::cout << "IMU CSV reader and validation tests passed\n";
    return 0;
}
catch (const std::exception& error)
{
    std::cerr << error.what() << '\n';
    return 1;
}
