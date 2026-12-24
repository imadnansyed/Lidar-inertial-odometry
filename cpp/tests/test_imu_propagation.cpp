#include "lio/imu/imu_noise_model.hpp"
#include "lio/initialization/static_initialization.hpp"
#include "lio/io/imu_csv_reader.hpp"
#include "lio/odometry/imu_propagation.hpp"

#include <cmath>
#include <iostream>
#include <limits>
#include <stdexcept>

namespace {
void check(bool ok, const char* message)
{
    if (!ok) throw std::runtime_error(message);
}

void near(double actual, double expected, const char* field, double tolerance = 1e-13)
{
    check(std::abs(actual - expected) < tolerance, field);
}
}

int main()
try {
    const auto config = lio::LioConfig::load(LIO_FIXTURES_DIR "/stage4.yaml");
    const auto readings = lio::IMUReader{}.readPx4ImuCsv(
        LIO_FIXTURES_DIR "/stage5.csv", config.imu.frame);
    const auto initial = lio::ImuStaticInit(config).initialize(readings);
    check(initial.last_index == 5 && readings.size() == 26, "Unexpected fixture");
    const auto Qc = lio::ImuNoiseModel(config.imu_noise).Qc();
    auto state = initial.state;
    auto motion_only = state;
    auto P = initial.P0;

    for (std::size_t i = initial.last_index + 1; i < readings.size(); ++i) {
        const auto& a = readings[i-1];
        const auto& b = readings[i];
        lio::propagateImu(state, P, a, b, Qc);
        lio::propagateImu(motion_only, a, b);
        check(state.timestamp_ns == b.timestamp_ns, "State clock");
        check(state.T_WI.matrix().isApprox(motion_only.T_WI.matrix()) &&
              state.velocity.isApprox(motion_only.velocity), "Stage 5A mismatch");
        check(P.isApprox(P.transpose()) && P.llt().info() == Eigen::Success,
              "Covariance must remain symmetric and positive definite in this example");

        if (i == 6) {
            near(state.T_WI.translation().x(), 0.0000124999984375, "Initial position X");
            near(state.velocity.y(), 0.00000249999989583, "Midpoint velocity Y");
            near(P(3,3), 0.0100000625, "Position variance");
            near(P(6,6), 0.00250026309025, "Velocity variance");
            near(P(9,9), 0.0000010000005, "Gyro bias variance", 1e-18);
            near(P(12,12), 0.00010000005, "Accel bias variance", 1e-16);
            near(P(3,6), 0.0000125, "Position/velocity");
            near(P(6,12), -5e-7, "Velocity/accel bias");
            near(P(1,6), -4.905e-6, "Pitch/velocity");
            near(P(0,9), -5e-9, "Angle/gyro bias");
            near(P(3,12), 0.0, "First-order position/bias at first interval");
        }
        if (i == 7) near(P(3,12), -2.5e-9, "Second interval position/bias");
    }

    const auto& R = state.T_WI.rotation();
    near(std::atan2(R(1,0), R(0,0)), 0.039, "Final yaw");
    near(state.T_WI.translation().x(), 0.0095112935003504, "Final X");
    near(state.T_WI.translation().y(), 0.000123734331398417, "Final Y");
    near(state.velocity.x(), 0.194950603125971, "Final velocity X");
    near(state.velocity.y(), 0.00380201869091731, "Final velocity Y");
    near(state.velocity.z(), 0.0, "Gravity compensation");
    near(P(3,3), 0.0100252206329436, "Final position variance");
    near(P(6,6), 0.00259764401744044, "Final velocity variance");
    near(P(3,12), -4.74952763179e-7, "Final position/bias");
    check(state.gyro_bias == initial.state.gyro_bias && state.accel_bias == initial.state.accel_bias &&
          state.gravity == initial.state.gravity && state.T_IL.matrix() == initial.state.T_IL.matrix(),
          "Prediction changed biases, gravity or extrinsics");

    // A stationary interval with a different dt checks that time comes from the samples.
    auto still = initial.state;
    lio::ImuCovariance zero = lio::ImuCovariance::Zero();
    auto a = readings[5];
    auto b = a;
    b.timestamp_ns += 7000000;
    lio::propagateImu(still, zero, a, b, Qc);
    check(still.T_WI.matrix().isIdentity() && still.velocity.isZero(1e-13), "Stationary drift");
    near(zero(6,6), 4e-6 * .007, "Continuous noise discretization", 1e-18);

    // Neither output may change on a failed update.
    const auto before = P;
    const auto time = state.timestamp_ns;
    auto next = readings.back();
    bool rejected = false;
    try { lio::propagateImu(state, P, next, next, Qc); }
    catch (const std::invalid_argument&) { rejected = true; }
    check(rejected && P == before && state.timestamp_ns == time, "Duplicate time");
    next.timestamp_ns += 5000000;
    auto invalid = Qc;
    invalid(0,0) = std::numeric_limits<double>::quiet_NaN();
    rejected = false;
    try { lio::propagateImu(state, P, readings.back(), next, invalid); }
    catch (const std::runtime_error&) { rejected = true; }
    check(rejected && P == before && state.timestamp_ns == time, "Partial state update");
    std::cout << "Prediction and Propagation passed for 20 intervals\n";
    return 0;
} catch (const std::exception& error) {
    std::cerr << error.what() << '\n';
    return 1;
}
