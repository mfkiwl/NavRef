#include "navref/core/gnss_time.hpp"

#include <limits>
#include <stdexcept>

namespace navref {
namespace {

constexpr auto kMin = std::numeric_limits<std::int64_t>::min();
constexpr auto kMax = std::numeric_limits<std::int64_t>::max();

std::int64_t checked_add(std::int64_t a, std::int64_t b) {
    if ((b > 0 && a > kMax - b) || (b < 0 && a < kMin - b)) {
        throw std::overflow_error("GPST nanosecond addition overflow");
    }
    return a + b;
}

std::int64_t checked_week_product(std::int64_t week) {
    if (week > kMax / kNanosecondsPerGpsWeek || week < kMin / kNanosecondsPerGpsWeek) {
        throw std::overflow_error("GPS week outside GPST representation");
    }
    return week * kNanosecondsPerGpsWeek;
}

} // namespace

GnssTime GnssTime::from_week_tow(std::int64_t week, std::int64_t tow_ns) {
    if (tow_ns < 0 || tow_ns >= kNanosecondsPerGpsWeek) {
        throw std::invalid_argument("GPS TOW must be within one week");
    }
    // For negative weeks, use the next week boundary to avoid a transient
    // overflow when the earliest representable instant falls inside a week.
    if (week < 0) {
        return from_gpst_ns(checked_add(checked_week_product(week + 1),
                                        tow_ns - kNanosecondsPerGpsWeek));
    }
    return from_gpst_ns(checked_add(checked_week_product(week), tow_ns));
}

GpsWeekTime GnssTime::week_tow() const noexcept {
    auto week = gpst_ns_ / kNanosecondsPerGpsWeek;
    auto tow = gpst_ns_ % kNanosecondsPerGpsWeek;
    if (tow < 0) {
        --week;
        tow += kNanosecondsPerGpsWeek;
    }
    return {week, tow};
}

GnssTime GnssTime::add_ns(std::int64_t duration_ns) const {
    return from_gpst_ns(checked_add(gpst_ns_, duration_ns));
}

std::int64_t GnssTime::difference_ns(GnssTime earlier) const {
    const auto b = earlier.gpst_ns_;
    if ((b > 0 && gpst_ns_ < kMin + b) || (b < 0 && gpst_ns_ > kMax + b)) {
        throw std::overflow_error("GPST duration outside int64 range");
    }
    return gpst_ns_ - b;
}

double GnssTime::difference_seconds(GnssTime earlier) const {
    return static_cast<double>(difference_ns(earlier)) /
           static_cast<double>(kNanosecondsPerSecond);
}

} // namespace navref
