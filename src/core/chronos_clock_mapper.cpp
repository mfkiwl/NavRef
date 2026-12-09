#include "navref/core/chronos_clock_mapper.hpp"

#include <cmath>
#include <limits>
#include <stdexcept>

namespace navref {

ChronosClockMapper::ChronosClockMapper(std::int64_t reference_tick, GnssTime reference_time,
                                       double nanoseconds_per_tick)
    : reference_tick_(reference_tick), reference_time_(reference_time),
      nanoseconds_per_tick_(nanoseconds_per_tick) {
    if (!std::isfinite(nanoseconds_per_tick_) || nanoseconds_per_tick_ <= 0.0) {
        throw std::invalid_argument("Clock scale must be finite and positive");
    }
}

GnssTime ChronosClockMapper::map_to_gpst(std::int64_t tick) const {
    constexpr auto kMin = std::numeric_limits<std::int64_t>::min();
    constexpr auto kMax = std::numeric_limits<std::int64_t>::max();
    if ((reference_tick_ > 0 && tick < kMin + reference_tick_) ||
        (reference_tick_ < 0 && tick > kMax + reference_tick_)) {
        throw std::overflow_error("Clock tick difference overflow");
    }
    const auto delta_ticks = tick - reference_tick_;
    // A double exactly represents integers only through 2^53. Re-anchor
    // long segments instead of silently dropping individual counter ticks.
    constexpr std::int64_t kExactDoubleIntegerLimit = 9007199254740992LL;
    if (delta_ticks < -kExactDoubleIntegerLimit || delta_ticks > kExactDoubleIntegerLimit) {
        throw std::overflow_error("Clock segment requires a nearer anchor");
    }
    const double delta_ns = std::round(static_cast<double>(delta_ticks) * nanoseconds_per_tick_);
    // Keep the fractional calculation local. Reject durations outside the
    // exact-integer range of double rather than claim nanosecond precision.
    if (!std::isfinite(delta_ns) ||
        std::abs(delta_ns) > static_cast<double>(kExactDoubleIntegerLimit)) {
        throw std::overflow_error("Clock duration requires a nearer anchor");
    }
    return reference_time_.add_ns(static_cast<std::int64_t>(delta_ns));
}

} // namespace navref
