#pragma once

#include <cstdint>

namespace navref {

inline constexpr std::int64_t kNanosecondsPerSecond = 1000000000LL;
inline constexpr std::int64_t kNanosecondsPerGpsWeek = 604800LL * kNanosecondsPerSecond;

struct GpsWeekTime {
    std::int64_t week;
    std::int64_t tow_ns;
};

// A valid GPST instant. Use std::optional<GnssTime> for unresolved time.
// Zero means the GPS epoch, not invalid time.
class GnssTime {
public:
    [[nodiscard]] static constexpr GnssTime from_gpst_ns(std::int64_t ns) noexcept {
        return GnssTime(ns);
    }

    // Full (unwrapped) GPS week, canonical TOW in [0, week length).
    // Throws on invalid TOW or a result outside the int64 representation.
    [[nodiscard]] static GnssTime from_week_tow(std::int64_t week, std::int64_t tow_ns);
    [[nodiscard]] constexpr std::int64_t gpst_ns() const noexcept { return gpst_ns_; }
    [[nodiscard]] GpsWeekTime week_tow() const noexcept;

    [[nodiscard]] GnssTime add_ns(std::int64_t duration_ns) const;
    [[nodiscard]] std::int64_t difference_ns(GnssTime earlier) const;
    [[nodiscard]] double difference_seconds(GnssTime earlier) const;

    friend constexpr bool operator==(GnssTime a, GnssTime b) noexcept {
        return a.gpst_ns_ == b.gpst_ns_;
    }
    friend constexpr bool operator!=(GnssTime a, GnssTime b) noexcept { return !(a == b); }
    friend constexpr bool operator<(GnssTime a, GnssTime b) noexcept {
        return a.gpst_ns_ < b.gpst_ns_;
    }
    friend constexpr bool operator>(GnssTime a, GnssTime b) noexcept { return b < a; }
    friend constexpr bool operator<=(GnssTime a, GnssTime b) noexcept { return !(b < a); }
    friend constexpr bool operator>=(GnssTime a, GnssTime b) noexcept { return !(a < b); }

private:
    explicit constexpr GnssTime(std::int64_t ns) noexcept : gpst_ns_(ns) {}
    std::int64_t gpst_ns_;
};

} // namespace navref
