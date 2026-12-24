#include "lio/odometry/imu_propagation.hpp"
#include "lio/common/math.hpp"

#include <stdexcept>

namespace lio {
namespace {

using Eigen::Matrix3d;
using Eigen::Vector3d;
using NoiseMatrix = Eigen::Matrix<double, 12, 12>;

// interval between two IMU samples, with bias-corrected measurements
struct Interval {
    double dt;
    Vector3d omega;
    Vector3d force;
};

// Compute one set of inputs for both predictions.
Interval makeInterval(const NavigationState& state, const ImuSample& previous,
                      const ImuSample& current)
{
    // we dont have to validate the timestamps and measurements here because the caller should have already done that
    return {
        static_cast<double>(current.timestamp_ns - previous.timestamp_ns) * 1e-9,
        0.5 * (previous.angular_velocity + current.angular_velocity) - state.gyro_bias,
        0.5 * (previous.acceleration + current.acceleration) - state.accel_bias
    };
}

//  Integrate the nominal state at the midpoint.
NavigationState predictMotion(const NavigationState& start, const Interval& u,
                              std::int64_t end_time_ns)
{
    const auto& R = start.T_WI.rotation();
    const Vector3d dtheta = u.omega * u.dt;
    const Matrix3d R_mid = R * math::Exp(0.5 * dtheta);
    const Vector3d a_world = R_mid * u.force + start.gravity;

    const Matrix3d R_next = R * math::Exp(dtheta);
    const Vector3d p_next = start.T_WI.translation() + start.velocity * u.dt
                          + 0.5 * a_world * u.dt * u.dt;
    const Vector3d v_next = start.velocity + a_world * u.dt;
    if (!R_next.allFinite() || !p_next.allFinite() || !v_next.allFinite()) {
        throw std::runtime_error("IMU propagation produced a non-finite state");
    }

    NavigationState next = start;  // Preserve bias estimates, gravity and extrinsics.
    next.T_WI = SE3(R_next, p_next);
    next.velocity = v_next;
    next.timestamp_ns = end_time_ns;
    return next;
}

//  Linearize at the start of this interval, with fixed world gravity.
ImuCovariance predictCovariance(const ImuCovariance& P, const Matrix3d& R,
                                const Interval& u, const NoiseMatrix& Qc)
{
    constexpr int theta = 0, pos = 3, vel = 6, bg = 9, ba = 12;
    const Matrix3d I = Matrix3d::Identity();

    // Error dynamics. The rotation sensitivity uses body specific force.
    ImuCovariance F = ImuCovariance::Zero();
    F.block<3, 3>(theta, theta) = -math::skew(u.omega);
    F.block<3, 3>(theta, bg) = -I;
    F.block<3, 3>(pos, vel) = I;
    F.block<3, 3>(vel, theta) = -R * math::skew(u.force);
    F.block<3, 3>(vel, ba) = -R;

    // Noise columns: gyro, accelerometer, gyro walk, accelerometer walk.
    Eigen::Matrix<double, 15, 12> G = Eigen::Matrix<double, 15, 12>::Zero();
    G.block<3, 3>(theta, 0) = -I;
    G.block<3, 3>(vel, 3) = -R;
    G.block<3, 3>(bg, 6) = I;
    G.block<3, 3>(ba, 9) = I;

    // First-order discretization. Apply dt to continuous Qc once.
    const ImuCovariance Phi = ImuCovariance::Identity() + F * u.dt;
    const ImuCovariance Qd = (G * Qc * G.transpose()) * u.dt;
    const ImuCovariance predicted = Phi * P * Phi.transpose() + Qd;
    if (!predicted.allFinite()) {
        throw std::runtime_error("IMU propagation produced a non-finite covariance");
    }
    // Remove roundoff asymmetry without overwriting either operand.
    return 0.5 * predicted + 0.5 * predicted.transpose();
}

} // namespace

void propagateImu(NavigationState& state, const ImuSample& previous, const ImuSample& current)
{
    const Interval u = makeInterval(state, previous, current);
    state = predictMotion(state, u, current.timestamp_ns);
}

void propagateImu(NavigationState& state, ImuCovariance& P,
                  const ImuSample& previous, const ImuSample& current,
                  const NoiseMatrix& Qc)
{
    const Interval u = makeInterval(state, previous, current);
    const auto next = predictMotion(state, u, current.timestamp_ns);
    const auto P_next = predictCovariance(P, state.T_WI.rotation(), u, Qc);

    // Commit only after both calculations succeed.
    state = next;
    P = P_next;
}

} // namespace lio
