#pragma once

#include "navref/core/gnss_time.hpp"

namespace navref {

/** One calibrated affine clock segment; fitting and segment validation are external. */
class ChronosClockMapper {
public:
    ChronosClockMapper(std::int64_t reference_tick, GnssTime reference_time,
                       double nanoseconds_per_tick);

    [[nodiscard]] GnssTime map_to_gpst(std::int64_t tick) const;

private:
    std::int64_t reference_tick_;
    GnssTime reference_time_;
    double nanoseconds_per_tick_;
};

}
