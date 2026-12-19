#include <limits>
#include <cstdint>
#include "lio/common/types.hpp"
#include "lio/common/config.hpp"


namespace lio{
    enum class ImuStatus
{
    Valid,
    InvalidTimestamp,
    InvalidAcceleration,
    InvalidGyroscope,
    InvalidAccelOffset,
    DuplicateTimestamp,
    OutOfOrder,
    AccelerationOutOfRange,
    GyroscopeOutOfRange,
    TimeGap
};

    class ImuValidator{
        public:
            explicit ImuValidator(const ImuValidationConfig& config);
            ImuStatus validate(
                            const ImuSample& current,
                            const ImuSample* previous
                        );

        private:
            ImuValidationConfig config_;
    };
}