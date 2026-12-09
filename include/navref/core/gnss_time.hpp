#pragma once

#include <cstdint>

namespace navref {

inline constexpr std::int64_t kNanosecondsPerSecond = 1000000000LL;
inline constexpr std::int64_t kNanosecondsPerGpsWeek = 604800LL * kNanosecondsPerSecond;

struct GpsWeekTime {
    std::int64_t week;
    std::int64_t tow_ns;
};

/** A valid GPST instant; absence uses std::optional<GnssTime>, not zero. */
class GnssTime {
public:
    /**
     * @brief Construct a GPST instant from integer nanoseconds.
     * @param ns Signed nanoseconds since the GPS epoch.
     * @return The corresponding GPST instant.
     */
    [[nodiscard]] static constexpr GnssTime from_gpst_ns(std::int64_t ns) noexcept {
        return GnssTime(ns);
    }

    [[nodiscard]] static GnssTime from_week_tow(std::int64_t week, std::int64_t tow_ns);
    /**
     * @brief Obtain the exact integer GPST representation.
     * @return Signed nanoseconds since the GPS epoch.
     */
    [[nodiscard]] constexpr std::int64_t gpst_ns() const noexcept { return gpst_ns_; }
    [[nodiscard]] GpsWeekTime week_tow() const noexcept;

    [[nodiscard]] GnssTime add_ns(std::int64_t duration_ns) const;
    [[nodiscard]] std::int64_t difference_ns(GnssTime earlier) const;
    [[nodiscard]] double difference_seconds(GnssTime earlier) const;

    /**
     * @brief Test whether two GPST instants are equal.
     * @param a First GPST instant.
     * @param b Second GPST instant.
     * @return True if the comparison holds.
     */
    friend constexpr bool operator==(GnssTime a, GnssTime b) noexcept {
        return a.gpst_ns_ == b.gpst_ns_;
    }
    /**
     * @brief Test whether two GPST instants differ.
     * @param a First GPST instant.
     * @param b Second GPST instant.
     * @return True if the comparison holds.
     */
    friend constexpr bool operator!=(GnssTime a, GnssTime b) noexcept { return !(a == b); }
    /**
     * @brief Test whether the first instant precedes the second.
     * @param a First GPST instant.
     * @param b Second GPST instant.
     * @return True if the comparison holds.
     */
    friend constexpr bool operator<(GnssTime a, GnssTime b) noexcept {
        return a.gpst_ns_ < b.gpst_ns_;
    }
    /**
     * @brief Test whether the first instant follows the second.
     * @param a First GPST instant.
     * @param b Second GPST instant.
     * @return True if the comparison holds.
     */
    friend constexpr bool operator>(GnssTime a, GnssTime b) noexcept { return b < a; }
    /**
     * @brief Test whether the first instant precedes or equals the second.
     * @param a First GPST instant.
     * @param b Second GPST instant.
     * @return True if the comparison holds.
     */
    friend constexpr bool operator<=(GnssTime a, GnssTime b) noexcept { return !(b < a); }
    /**
     * @brief Test whether the first instant follows or equals the second.
     * @param a First GPST instant.
     * @param b Second GPST instant.
     * @return True if the comparison holds.
     */
    friend constexpr bool operator>=(GnssTime a, GnssTime b) noexcept { return !(a < b); }

private:
    /**
     * @brief Initialize the integer time representation.
     * @param ns Signed nanoseconds since the GPS epoch.
     */
    explicit constexpr GnssTime(std::int64_t ns) noexcept : gpst_ns_(ns) {}
    std::int64_t gpst_ns_;
};

}
