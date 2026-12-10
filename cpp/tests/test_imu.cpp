#include "lio/common/math.hpp"
#include "lio/io/imu_csv_reader.hpp"
#include "lio/odometry/imu_propagation.hpp"

#include <cmath>
#include <iostream>
#include <sstream>
#include <stdexcept>

namespace {

void require(bool condition, const char* description)
{
    if (!condition) {
        throw std::runtime_error(description);
    }
}

void testCsvReader()
{
    std::istringstream csv(
        "timestamp,gyro_rad[0],gyro_rad[1],gyro_rad[2],accelerometer_timestamp_relative,"
        "accelerometer_m_s2[0],accelerometer_m_s2[1],accelerometer_m_s2[2]\r\n"
        "1000,1,2,3,-500,0,0,-8\r\n"
        "2000,1,2,3,-500,2,4,-10\r\n"
        "3000,1,2,3,-500,4,8,-12\r\n"
    );
    const auto samples = lio::readPx4ImuCsv(csv);
    require(samples.size() == 2, "Drop unbracketed gyro timestamps");
    require(samples[0].timestamp_ns == 1'000'000, "Convert microseconds into nanoseconds");
    require(samples[0].angular_velocity.isApprox(Eigen::Vector3d(1, -2, -3)), "Convert gyro FRD to FLU");
    require(samples[0].acceleration.isApprox(Eigen::Vector3d(1, -2, 9)), "Align accelerometer and gyro");
    require(samples[1].acceleration.isApprox(Eigen::Vector3d(3, -6, 11)), "Align second accelerometer reading");
}

void testPropagation()
{
    constexpr double tolerance = 1e-10;
    lio::ImuSample previous;
    previous.timestamp_ns = 1'000'000'000;
    previous.acceleration.z() = 9.81;
    lio::ImuSample current = previous;
    current.timestamp_ns += 500'000'000;

    lio::NavigationState stationary;
    stationary.timestamp_ns = previous.timestamp_ns;
    lio::propagateImu(stationary, previous, current);
    require(stationary.timestamp_ns == current.timestamp_ns, "Advance state timestamp");
    require(stationary.velocity.norm() < tolerance, "Stationary velocity stays zero");
    require(stationary.T_WI.matrix().isApprox(Eigen::Matrix4d::Identity(), tolerance), "Stationary pose stays fixed");

    lio::NavigationState turning;
    turning.timestamp_ns = previous.timestamp_ns;
    turning.gyro_bias.z() = 0.1;
    previous.angular_velocity.z() = current.angular_velocity.z() = 0.9;
    lio::propagateImu(turning, previous, current);
    require(std::abs(lio::math::Log(turning.T_WI.rotation()).z() - 0.4) < tolerance, "Integrate a bias-corrected turn");
    require(turning.T_WI.translation().norm() < tolerance, "Yaw rotation alone does not translate the IMU");

    lio::NavigationState moving;
    moving.timestamp_ns = previous.timestamp_ns;
    moving.accel_bias.x() = 0.2;
    previous.angular_velocity.setZero();
    current.angular_velocity.setZero();
    previous.acceleration.x() = current.acceleration.x() = 2.2;
    lio::propagateImu(moving, previous, current);
    require(moving.velocity.isApprox(Eigen::Vector3d(1, 0, 0), tolerance), "Integrate world velocity");
    require(moving.T_WI.translation().isApprox(Eigen::Vector3d(0.25, 0, 0), tolerance), "Integrate world position");

    bool rejected = false;
    try {
        lio::propagateImu(moving, current, current);
    } catch (const std::invalid_argument&) {
        rejected = true;
    }
    require(rejected, "Reject duplicate sample times");
}

} // namespace

int main()
{
    try {
        testCsvReader();
        testPropagation();
        std::cout << "IMU reader and propagation tests passed\n";
        return 0;
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
}
