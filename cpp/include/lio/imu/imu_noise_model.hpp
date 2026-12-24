#pragma once

#include "lio/common/types.hpp"
#include "lio/common/config.hpp"

#include <Eigen/Core>

#include <vector>

namespace lio
{

class ImuNoiseModel
{
public:

    explicit ImuNoiseModel(
        const ImuNoiseConfig& config
    );

    static ImuStatistics computeStatistics(
        const std::vector<ImuSample>& samples
    );

    double gyroNoiseStd(double dt) const;

    double accelNoiseStd(double dt) const;

    double gyroBiasRandomWalkStd(double dt) const;

    double accelBiasRandomWalkStd(double dt) const;

    Eigen::Matrix<double, 12, 12> Qc() const;

private:

    ImuNoiseConfig config_;
};

}