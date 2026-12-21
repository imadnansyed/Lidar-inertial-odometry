#pragma once

#include "lio/common/types.hpp"
#include "lio/common/config.hpp"

#include <vector>

namespace lio
{

class ImuStaticInit
{
public:

    explicit ImuStaticInit(
        const ImuNoiseConfig& config
    );

    

    bool isStatic() const;


private:

    ImuNoiseConfig config_;
};

}