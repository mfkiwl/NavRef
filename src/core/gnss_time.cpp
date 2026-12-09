#include "navref/core/gnss_time.hpp"

#include <limits>
#include <stdexcept>

namespace navref {
namespace {

constexpr auto kMin = std::numeric_limits<std::int64_t>::min();
constexpr auto kMax = std::numeric_limits<std::int64_t>::max();

/**
 * @brief Add two signed integers without undefined overflow.
 * @param a First integer in nanoseconds.
 * @param b Second integer in nanoseconds.
 * @return Sum in nanoseconds.
 * @throws std::overflow_error If the sum is outside int64 range.
 */
std::int64_t checked_add(std::int64_t a, std::int64_t b) {
    if ((b > 0 && a > kMax - b) || (b < 0 && a < kMin - b)) {
        throw std::overflow_error("GPST nanosecond addition overflow");
    }
    return a + b;
}

/**
 * @brief Convert a full GPS week index to its boundary in nanoseconds.
 * @param week Signed full GPS week index.
 * @return Week-boundary GPST in nanoseconds.
 * @throws std::overflow_error If the product is outside int64 range.
 */
std::int64_t checked_week_product(std::int64_t week) {
    if (week > kMax / kNanosecondsPerGpsWeek || week < kMin / kNanosecondsPerGpsWeek) {
        throw std::overflow_error("GPS week outside GPST representation");
    }
    return week * kNanosecondsPerGpsWeek;
}

}

/**
 * @brief Construct a GPST instant from a full GPS week and canonical time of week.
 * @param week Signed full, unwrapped GPS week index.
 * @param tow_ns Nanoseconds of week in [0, kNanosecondsPerGpsWeek).
 * @return Corresponding GPST instant.
 * @throws std::invalid_argument If TOW is outside the canonical interval.
 * @throws std::overflow_error If the resulting time is outside int64 range.
 * @see docs/mathematical-reference.md, Section 1.
 */
GnssTime GnssTime::from_week_tow(std::int64_t week, std::int64_t tow_ns) {
    if (tow_ns < 0 || tow_ns >= kNanosecondsPerGpsWeek) {
        throw std::invalid_argument("GPS TOW must be within one week");
    }
    /* Use the next boundary to avoid transient overflow at the minimum GPST. */
    if (week < 0) {
        return from_gpst_ns(checked_add(checked_week_product(week + 1),
                                        tow_ns - kNanosecondsPerGpsWeek));
    }
    return from_gpst_ns(checked_add(checked_week_product(week), tow_ns));
}

/**
 * @brief Decompose integer GPST into full week and canonical nonnegative TOW.
 * @return Full GPS week and nanoseconds of week.
 */
GpsWeekTime GnssTime::week_tow() const noexcept {
    auto week = gpst_ns_ / kNanosecondsPerGpsWeek;
    auto tow = gpst_ns_ % kNanosecondsPerGpsWeek;
    if (tow < 0) {
        --week;
        tow += kNanosecondsPerGpsWeek;
    }
    return {week, tow};
}

/**
 * @brief Shift a GPST instant by a signed duration.
 * @param duration_ns Signed duration in nanoseconds.
 * @return Shifted GPST instant.
 * @throws std::overflow_error If the result is outside int64 range.
 */
GnssTime GnssTime::add_ns(std::int64_t duration_ns) const {
    return from_gpst_ns(checked_add(gpst_ns_, duration_ns));
}

/**
 * @brief Compute the signed time difference without floating-point conversion.
 * @param earlier Reference GPST instant; need not precede this instant.
 * @return This instant minus the reference in nanoseconds.
 * @throws std::overflow_error If the difference is outside int64 range.
 */
std::int64_t GnssTime::difference_ns(GnssTime earlier) const {
    const auto b = earlier.gpst_ns_;
    if ((b > 0 && gpst_ns_ < kMin + b) || (b < 0 && gpst_ns_ > kMax + b)) {
        throw std::overflow_error("GPST duration outside int64 range");
    }
    return gpst_ns_ - b;
}

/**
 * @brief Compute the signed local time difference in seconds.
 * @param earlier Reference GPST instant; need not precede this instant.
 * @return This instant minus the reference in seconds, converted after integer subtraction.
 * @throws std::overflow_error If the nanosecond difference is outside int64 range.
 */
double GnssTime::difference_seconds(GnssTime earlier) const {
    return static_cast<double>(difference_ns(earlier)) /
           static_cast<double>(kNanosecondsPerSecond);
}

}
