#include "lio/initialization/static_initialization.hpp"
#include "lio/imu/imu_noise_model.hpp"
#include "lio/preprocessing/imu_validation.hpp"

#include <cmath>
#include <stdexcept>

namespace lio {

ImuStaticInit::ImuStaticInit(const LioConfig& config) : config_(config)
{
    config_.validate();
}

bool ImuStaticInit::isStatic(const ImuStatistics& stats) const
{
    const auto& init = config_.initialization;
    const double force = (stats.mean_accel - init.accel_bias_prior).norm();
    return stats.std_accel.allFinite() && stats.std_gyro.allFinite() &&
           stats.std_accel.maxCoeff() < init.max_accel_std &&
           stats.std_gyro.maxCoeff() < init.max_gyro_std &&
           force > 0.0 && std::abs(force - config_.gravity.norm()) < init.gravity_tolerance &&
           stats.mean_gyro.norm() < init.max_gyro_norm;
}

StaticInitResult ImuStaticInit::initialize(const std::vector<ImuSample>& samples) const
{
    // configUse elapsed time, even when sample intervals vary.
    const auto& init = config_.initialization;
    ImuValidator validator(config_.imu_validation);
    std::size_t last = 0;
    for (; last < samples.size(); ++last) {
        const auto* previous = last == 0 ? nullptr : &samples[last - 1];
        if (validator.validate(samples[last], previous) != ImuStatus::Valid) {
            throw std::invalid_argument("Invalid IMU sample or time gap during initialization");
        }
        const auto elapsed_ns = samples[last].timestamp_ns - samples.front().timestamp_ns;
        if (elapsed_ns * 1e-9 >= init.duration) break;
    }
    if (last == samples.size()) {
        throw std::invalid_argument("Insufficient IMU time coverage for initialization");
    }

    StaticInitResult result;
    result.last_index = last;
    const std::vector<ImuSample> window(samples.begin(), samples.begin() + last + 1);
    result.statistics = ImuNoiseModel::computeStatistics(window);
    const auto& stats = result.statistics;
    if (!isStatic(stats)) {
        throw std::invalid_argument("Initial IMU window failed stationary checks");
    }

    // configA single pose cannot determine tilt and free accel bias together.
    auto& state = result.state;
    state.gyro_bias = stats.mean_gyro;
    state.gravity = config_.gravity;
    Eigen::Matrix3d R_WI = Eigen::Matrix3d::Identity();
    if (init.known_aligned) {
        // R_WI = I. Reject a large tilt or a reversed gravity convention.
        state.accel_bias = stats.mean_accel + state.gravity;
        if ((state.accel_bias - init.accel_bias_prior).norm() > init.gravity_tolerance) {
            throw std::invalid_argument("Check initial alignment, gravity sign and accel bias prior");
        }
    } else {
        state.accel_bias = init.accel_bias_prior;
        const Eigen::Vector3d down = -(stats.mean_accel - state.accel_bias);
        // Choose the shortest rotation. Absolute heading remains unobserved.
        R_WI = Eigen::Quaterniond::FromTwoVectors(down, state.gravity).toRotationMatrix();
    }

    // config The final stationary sample anchors the next propagation pair.
    state.timestamp_ns = samples[last].timestamp_ns;
    state.T_WI = SE3(R_WI, Eigen::Vector3d::Zero());
    state.velocity.setZero();
    state.T_IL = SE3(config_.extrinsics.rotation, config_.extrinsics.translation);

    // Convert each standard deviation to a variance exactly once.
    const auto& u = config_.initial_uncertainty;
    const double sigmas[] = {u.orientation_std, u.position_std, u.velocity_std,
                             u.gyro_bias_std, u.accel_bias_std};
    for (int i = 0; i < 5; ++i) {
        result.P0.diagonal().segment<3>(3 * i).setConstant(sigmas[i] * sigmas[i]);
    }
    return result;
}

} // namespace lio
