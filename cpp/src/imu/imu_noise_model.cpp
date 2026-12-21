#include "lio/imu/imu_noise_model.hpp"

#include <cmath>
#include <stdexcept>

namespace lio
{

ImuNoiseModel::ImuNoiseModel(
    const ImuNoiseConfig& config)
    : config_(config)
{
}

ImuStatistics ImuNoiseModel::computeStatistics(
    const std::vector<ImuSample>& samples)
{
    if (samples.size() < 2)
    {
        throw std::invalid_argument(
            "At least two IMU samples are required"
        );
    }

    ImuStatistics result;

    const double n =
        static_cast<double>(samples.size());

    // 1. Calculate mean
    for (const auto& sample : samples)
    {
        result.mean_accel += sample.acceleration;
        result.mean_gyro += sample.angular_velocity;
    }

    result.mean_accel /= n;
    result.mean_gyro /= n;

    // 2. Initialize variance
    Eigen::Vector3d accel_variance =
        Eigen::Vector3d::Zero();

    Eigen::Vector3d gyro_variance =
        Eigen::Vector3d::Zero();

    // 3. Calculate squared deviations
    for (const auto& sample : samples)
    {
        Eigen::Vector3d da =
            sample.acceleration - result.mean_accel;

        Eigen::Vector3d dg =
            sample.angular_velocity - result.mean_gyro;

        accel_variance +=
            da.cwiseProduct(da);

        gyro_variance +=
            dg.cwiseProduct(dg);
    }

    // 4. Calculate sample variance
    accel_variance /= (n - 1.0);
    gyro_variance /= (n - 1.0);

    // 5. Calculate standard deviation
    result.std_accel =
        accel_variance.cwiseSqrt();

    result.std_gyro =
        gyro_variance.cwiseSqrt();

    return result;
}

double ImuNoiseModel::gyroNoiseStd(double dt) const
{
    if (!std::isfinite(dt) || dt <= 0.0)
        throw std::invalid_argument("Invalid dt");

    return config_.gyro_noise_density / std::sqrt(dt);
}

double ImuNoiseModel::accelNoiseStd(double dt) const
{
    if (!std::isfinite(dt) || dt <= 0.0)
        throw std::invalid_argument("Invalid dt");

    return config_.accel_noise_density / std::sqrt(dt);
}

double ImuNoiseModel::gyroBiasRandomWalkStd(double dt) const
{
    if (!std::isfinite(dt) || dt <= 0.0)
        throw std::invalid_argument("Invalid dt");

    return config_.gyro_bias_random_walk * std::sqrt(dt);
}

double ImuNoiseModel::accelBiasRandomWalkStd(double dt) const
{
    if (!std::isfinite(dt) || dt <= 0.0)
        throw std::invalid_argument("Invalid dt");

    return config_.accel_bias_random_walk * std::sqrt(dt);
}

using Matrix12d = Eigen::Matrix<double, 12, 12>;

Matrix12d ImuNoiseModel::Qc() const
{
    Matrix12d Qc = Matrix12d::Zero();

    const Eigen::Matrix3d I =
        Eigen::Matrix3d::Identity();

    // Gyroscope measurement noise
    Qc.block<3, 3>(0, 0) =
        std::pow(config_.gyro_noise_density, 2) * I;

    // Accelerometer measurement noise
    Qc.block<3, 3>(3, 3) =
        std::pow(config_.accel_noise_density, 2) * I;

    // Gyroscope bias random walk
    Qc.block<3, 3>(6, 6) =
        std::pow(config_.gyro_bias_random_walk, 2) * I;

    // Accelerometer bias random walk
    Qc.block<3, 3>(9, 9) =
        std::pow(config_.accel_bias_random_walk, 2) * I;

    return Qc;
}


} // namespace lio