#include "lio/initialization/static_initialization.hpp"
#include "lio/io/imu_csv_reader.hpp"
#include "lio/odometry/imu_propagation.hpp"

#include <iostream>
#include <limits>
#include <stdexcept>

namespace {
void check(bool ok, const char* message)
{
    if (!ok) throw std::runtime_error(message);
}

template<class F>
void rejects(F fn, const char* message)
{
    try { fn(); }
    catch (const std::invalid_argument&) { return; }
    throw std::runtime_error(message);
}
}

int main()
try {
    using Eigen::Vector3d;
    const auto csv = lio::IMUReader{}.readPx4ImuCsv(LIO_FIXTURES_DIR "/stage4.csv", "FRD");
    auto config = lio::LioConfig::load(LIO_FIXTURES_DIR "/stage4.yaml");
    const lio::ImuStaticInit init(config);
    const auto result = init.initialize(csv);
    const auto& state = result.state;
    check(result.last_index == 5 && state.timestamp_ns == 25000000, "Window boundary");
    check(state.gyro_bias.isApprox(Vector3d(.02, .01, .03)), "Gyro bias");
    check(state.accel_bias.isApprox(Vector3d(.02, .03, .05)), "Accel bias");
    check(state.T_WI.matrix().isIdentity() && state.velocity.isZero(), "Initial pose");
    check(state.lidarPose().translation().isApprox(Vector3d(.1, 0, 0)), "Extrinsics");
    lio::ImuCovariance expected = lio::ImuCovariance::Zero();
    expected.diagonal() << 1e-4,1e-4,1e-4, .01,.01,.01, .0025,.0025,.0025,
                           1e-6,1e-6,1e-6, 1e-4,1e-4,1e-4;
    check(result.P0.isApprox(expected, 1e-12), "P0 order or variance");

    const auto full = lio::LioConfig::load(LIO_DEFAULT_CONFIG_PATH);
    const lio::ImuStaticInit startup(full);
    rejects([&]{ startup.initialize(csv); }, "Short window accepted");
    std::vector<lio::ImuSample> data(1002, csv.back());
    for (std::size_t i = 0; i < data.size(); ++i) data[i].timestamp_ns = i * 5000000LL;
    data.back().angular_velocity.x() += 1;
    const auto ready = startup.initialize(data);
    check(ready.last_index == 1000 && ready.state.timestamp_ns == 5000000000LL, "5 s window");
    auto next = ready.state;
    lio::propagateImu(next, data[ready.last_index], data[ready.last_index + 1]);
    check(next.timestamp_ns == data.back().timestamp_ns, "Propagation handoff");

    auto bad = csv;
    bad[2].timestamp_ns = 30000000;
    rejects([&]{ init.initialize(bad); }, "Time gap accepted");
    bad = csv;
    bad[1].angular_velocity.x() = 0.15;
    rejects([&]{ init.initialize(bad); }, "Rotation accepted");
    bad = csv;
    bad[2].acceleration.x() = std::numeric_limits<double>::quiet_NaN();
    rejects([&]{ init.initialize(bad); }, "NaN accepted");

    auto tilted = csv;
    for (auto& s : tilted) s.acceleration = Vector3d(0, -9.81, 0);
    rejects([&]{ init.initialize(tilted); }, "Unknown tilt treated as bias");
    config.initialization.known_aligned = false;
    config.initialization.accel_bias_prior = Vector3d(.02, .03, .05);
    for (auto& s : tilted) s.acceleration += config.initialization.accel_bias_prior;
    const auto level = lio::ImuStaticInit(config).initialize(tilted);
    check((level.state.T_WI.rotation() * (level.statistics.mean_accel - level.state.accel_bias)
           + level.state.gravity).norm() < 1e-10, "Gravity alignment");
    config.initial_uncertainty.position_std = -1;
    rejects([&]{ config.validate(); }, "Negative uncertainty accepted");
    std::cout << "Static initialization tests passed\n";
    return 0;
} catch (const std::exception& e) {
    std::cerr << e.what() << '\n';
    return 1;
}
