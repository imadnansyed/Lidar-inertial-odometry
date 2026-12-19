#include <cmath>
#include <limits>
#include <cstdint>
#include "../include/lio/preprocessing/imu_validation.hpp"

namespace lio{

ImuValidator::ImuValidator(
    const ImuValidationConfig& config)
    : config_(config)
{
}

ImuStatus ImuValidator::validate(
    const lio::ImuSample& current,
    const lio::ImuSample* previous)
{
    // 1. Timestamp
    if (current.timestamp_ns < 0)
        return lio::ImuStatus::InvalidTimestamp;

    // 2. Acceleration
    if (!current.acceleration.allFinite())
        return lio::ImuStatus::InvalidAcceleration;

    // 3. Angular velocity
    if (!current.angular_velocity.allFinite())
        return lio::ImuStatus::InvalidGyroscope;


    // 5. Accelerometer range
    if (current.acceleration.cwiseAbs().maxCoeff()
        > config_.max_accel)
        return lio::ImuStatus::AccelerationOutOfRange;

    // 6. Gyroscope range
    if (current.angular_velocity.cwiseAbs().maxCoeff()
        > config_.max_gyro)
        return lio::ImuStatus::GyroscopeOutOfRange;

    // 7. Temporal validation
    if (previous != nullptr)
    {
        if (current.timestamp_ns == previous->timestamp_ns)
            return lio::ImuStatus::DuplicateTimestamp;

        if (current.timestamp_ns < previous->timestamp_ns)
            return lio::ImuStatus::OutOfOrder;

        const double dt = static_cast<double>(current.timestamp_ns - previous->timestamp_ns) * 1e-9;
        if (dt > config_.max_dt)
            return lio::ImuStatus::TimeGap;
    }

    return lio::ImuStatus::Valid;
}
} //lio