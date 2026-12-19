#pragma once

#include "lio/common/types.hpp"
#include "lio/common/config.hpp"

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

private:

    ImuNoiseConfig config_;
};

}