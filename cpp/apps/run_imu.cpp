#include "lio/io/imu_csv_reader.hpp"
#include "lio/odometry/imu_propagation.hpp"
#include "lio/odometry/trajectory_io.hpp"

#include <algorithm>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <stdexcept>

int main(int argc, char* argv[])
{
    if (argc < 2 || argc > 3) {
        std::cerr << "Usage: imu_replay <sensor_combined.csv> [output.tum]\n";
        return EXIT_FAILURE;
    }

    try {
        const std::filesystem::path input_path(argv[1]);
        const std::filesystem::path output_path(argc == 3 ? argv[2] : "imu_trajectory.tum");
        std::ifstream input(input_path);
        if (!input) {
            throw std::runtime_error("Cannot open IMU CSV: " + input_path.string());
        }
        if (std::filesystem::exists(output_path) && std::filesystem::equivalent(input_path, output_path)) {
            throw std::runtime_error("Choose a different path for the replay output");
        }

        const auto samples = lio::readPx4ImuCsv(input);
        if (samples.size() < 2) {
            throw std::runtime_error("IMU replay needs at least two aligned samples");
        }

        // Offline initialization assumes the recording starts at rest.
        lio::NavigationState state;
        state.timestamp_ns = samples.front().timestamp_ns;
        constexpr int64_t initial_window_ns = 1'000'000'000;
        Eigen::Vector3d mean_force = Eigen::Vector3d::Zero();
        std::size_t initial_count = 0;
        for (const auto& sample : samples) {
            if (sample.timestamp_ns - state.timestamp_ns >= initial_window_ns) {
                break;
            }
            mean_force += sample.acceleration;
            state.gyro_bias += sample.angular_velocity;
            ++initial_count;
        }
        mean_force /= static_cast<double>(initial_count);
        state.gyro_bias /= static_cast<double>(initial_count);
        if (!mean_force.allFinite() || mean_force.norm() < 1e-6) {
            throw std::runtime_error("Cannot initialize tilt from the initial specific force");
        }
        const auto initial_rotation = Eigen::Quaterniond::FromTwoVectors(mean_force, -state.gravity);
        state.T_WI = lio::SE3(initial_rotation.toRotationMatrix(), Eigen::Vector3d::Zero());

        lio::Trajectory trajectory;
        trajectory.addPose(0, state.T_WI);
        int64_t largest_gap_ns = 0;
        for (std::size_t i = 1; i < samples.size(); ++i) {
            largest_gap_ns = std::max(largest_gap_ns, samples[i].timestamp_ns - samples[i - 1].timestamp_ns);
            lio::propagateImu(state, samples[i - 1], samples[i]);
            trajectory.addPose(state.timestamp_ns - samples.front().timestamp_ns, state.T_WI);
        }

        lio::TrajectoryWriter{}.writeTUM(trajectory, output_path.string());
        const double duration_s = static_cast<double>(trajectory.poses().back().timestamp_ns) * 1e-9;
        std::cout << std::fixed << std::setprecision(3)
                  << "IMU samples and poses: " << samples.size() << '\n'
                  << "Duration: " << duration_s << " s\n"
                  << "Mean sample rate: " << (samples.size() - 1) / duration_s << " Hz\n"
                  << "Largest sample gap: " << static_cast<double>(largest_gap_ns) * 1e-6 << " ms\n"
                  << "Initial samples assumed at rest: " << initial_count << '\n'
                  << "Initial specific force magnitude: " << mean_force.norm() << " m/s^2\n"
                  << "Estimated gyro bias: " << state.gyro_bias.transpose() << " rad/s\n"
                  << "Final integrated position: " << state.T_WI.translation().transpose() << " m\n"
                  << "Saved IMU-only trajectory: " << output_path.string() << '\n';
        return EXIT_SUCCESS;
    } catch (const std::exception& error) {
        std::cerr << "IMU replay failed: " << error.what() << '\n';
        return EXIT_FAILURE;
    }
}
