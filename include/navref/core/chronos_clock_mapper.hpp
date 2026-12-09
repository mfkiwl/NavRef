#pragma once

#include "navref/core/gnss_time.hpp"

namespace navref {

// One already-calibrated affine clock segment. Counter unwrapping,
// anchor fitting, segment validity and latency estimation are separate.
class ChronosClockMapper {
public:
    ChronosClockMapper(std::int64_t reference_tick, GnssTime reference_time,
                       double nanoseconds_per_tick);

    // Input is an unwrapped tick in the caller-selected valid segment.
    [[nodiscard]] GnssTime map_to_gpst(std::int64_t tick) const;

private:
    std::int64_t reference_tick_;
    GnssTime reference_time_;
    double nanoseconds_per_tick_;
};

} // namespace navref
