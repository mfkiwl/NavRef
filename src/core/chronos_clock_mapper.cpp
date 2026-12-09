#include "navref/core/chronos_clock_mapper.hpp"

#include <cmath>
#include <limits>
#include <stdexcept>

namespace navref {

/**
 * @brief Construct an affine mapping for an already calibrated clock segment.
 * @param reference_tick Unwrapped sensor tick at the anchor.
 * @param reference_time GPST instant at the anchor.
 * @param nanoseconds_per_tick Positive finite clock scale in ns/tick.
 * @throws std::invalid_argument If the clock scale is invalid.
 */
ChronosClockMapper::ChronosClockMapper(std::int64_t reference_tick, GnssTime reference_time,
                                       double nanoseconds_per_tick)
    : reference_tick_(reference_tick), reference_time_(reference_time),
      nanoseconds_per_tick_(nanoseconds_per_tick) {
    if (!std::isfinite(nanoseconds_per_tick_) || nanoseconds_per_tick_ <= 0.0) {
        throw std::invalid_argument("Clock scale must be finite and positive");
    }
}

/**
 * @brief Map an unwrapped sensor tick to integer GPST using the affine clock model.
 * @param tick Unwrapped sensor tick in the caller-selected valid segment.
 * @return GPST time rounded to the nearest nanosecond, with ties away from zero.
 * @throws std::overflow_error If the tick difference, local duration or absolute GPST exceeds supported precision or range.
 * @details Evaluate relative to the integer anchor; restrict relative ticks and duration to the exact integer range of double.
 * @see docs/mathematical-reference.md, Section 1.
 */
GnssTime ChronosClockMapper::map_to_gpst(std::int64_t tick) const {
    constexpr auto kMin = std::numeric_limits<std::int64_t>::min();
    constexpr auto kMax = std::numeric_limits<std::int64_t>::max();
    if ((reference_tick_ > 0 && tick < kMin + reference_tick_) ||
        (reference_tick_ < 0 && tick > kMax + reference_tick_)) {
        throw std::overflow_error("Clock tick difference overflow");
    }
    const auto delta_ticks = tick - reference_tick_;
    constexpr std::int64_t kExactDoubleIntegerLimit = 9007199254740992LL;
    if (delta_ticks < -kExactDoubleIntegerLimit || delta_ticks > kExactDoubleIntegerLimit) {
        throw std::overflow_error("Clock segment requires a nearer anchor");
    }
    const double delta_ns = std::round(static_cast<double>(delta_ticks) * nanoseconds_per_tick_);
    if (!std::isfinite(delta_ns) ||
        std::abs(delta_ns) > static_cast<double>(kExactDoubleIntegerLimit)) {
        throw std::overflow_error("Clock duration requires a nearer anchor");
    }
    return reference_time_.add_ns(static_cast<std::int64_t>(delta_ns));
}

}
