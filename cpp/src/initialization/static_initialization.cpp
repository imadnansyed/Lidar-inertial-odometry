#include "lio/initialization/imu_static_initialization.hpp"

namespace lio
{

    ImuStaticInit::isStatic() const{

        /*
        Will use 4 conditions to determine if the IMU is static:
        1. The standard deviation of the accelerometer readings is below a threshold.
        2. The standard deviation of the gyroscope readings is below a threshold.
        3. The mean acceleration is close to the gravity vector (0, 0, -9.81) m/s^2.
        4. The mean angular velocity is close to zero.
        If all four conditions are met, the IMU is considered static.
        */


    }

}