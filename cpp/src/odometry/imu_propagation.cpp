#include "lio/odometry/imu_propagation.hpp"

#include "lio/common/math.hpp"

#include <stdexcept>

namespace lio {

void propagateImu(NavigationState& state, const ImuSample& previous, const ImuSample& current)
{
    if (state.timestamp_ns != previous.timestamp_ns || previous.timestamp_ns < 0 ||
        current.timestamp_ns <= previous.timestamp_ns) {
        throw std::invalid_argument("IMU propagation requires consecutive, increasing sample times");
    }
    if (!previous.angular_velocity.allFinite() || !current.angular_velocity.allFinite() ||
        !previous.acceleration.allFinite() || !current.acceleration.allFinite()) {
        throw std::invalid_argument("IMU measurements must be finite");
    }

    const double dt = static_cast<double>(current.timestamp_ns - previous.timestamp_ns) * 1e-9;
    const Eigen::Vector3d angular_rate =
        0.5 * (previous.angular_velocity + current.angular_velocity) - state.gyro_bias;
    const Eigen::Vector3d specific_force =
        0.5 * (previous.acceleration + current.acceleration) - state.accel_bias;
    const auto& start_rotation = state.T_WI.rotation();
    const Eigen::Vector3d rotation_increment = angular_rate * dt;
    const Eigen::Matrix3d midpoint_rotation = start_rotation * math::Exp(0.5 * rotation_increment);
    const Eigen::Matrix3d end_rotation = start_rotation * math::Exp(rotation_increment);
    const Eigen::Vector3d world_acceleration = midpoint_rotation * specific_force + state.gravity;
    const Eigen::Vector3d end_position =
        state.T_WI.translation() + state.velocity * dt + 0.5 * world_acceleration * dt * dt;
    const Eigen::Vector3d end_velocity = state.velocity + world_acceleration * dt;
    if (!end_rotation.allFinite() || !end_position.allFinite() || !end_velocity.allFinite()) {
        throw std::runtime_error("IMU propagation produced a non-finite state");
    }

    state.T_WI = SE3(end_rotation, end_position);
    state.velocity = end_velocity;
    state.timestamp_ns = current.timestamp_ns;
}

} // namespace lio
