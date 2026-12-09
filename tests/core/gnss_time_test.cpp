#include "navref/core/chronos_clock_mapper.hpp"
#include "navref/core/gnss_time.hpp"

#include <gtest/gtest.h>

#include <limits>
#include <stdexcept>

namespace navref {
namespace {

/**
 * @brief Verify gps Epoch And Week Boundary.
 */
TEST(GnssTime, GpsEpochAndWeekBoundary) {
    const auto epoch = GnssTime::from_week_tow(0, 0);
    EXPECT_EQ(epoch.gpst_ns(), 0);
    const auto before = GnssTime::from_week_tow(2400, kNanosecondsPerGpsWeek - 1);
    const auto after = before.add_ns(1);
    EXPECT_EQ(after.week_tow().week, 2401);
    EXPECT_EQ(after.week_tow().tow_ns, 0);
    EXPECT_EQ(after.difference_ns(before), 1);
    EXPECT_LT(before, after);
    EXPECT_DOUBLE_EQ(after.difference_seconds(before), 1e-9);
}

/**
 * @brief Verify negative Time Uses Canonical Week.
 */
TEST(GnssTime, NegativeTimeUsesCanonicalWeek) {
    const auto time = GnssTime::from_gpst_ns(-1);
    EXPECT_EQ(time.week_tow().week, -1);
    EXPECT_EQ(time.week_tow().tow_ns, kNanosecondsPerGpsWeek - 1);
    EXPECT_EQ(GnssTime::from_week_tow(-1, kNanosecondsPerGpsWeek - 1), time);
}

/**
 * @brief Verify extreme Values Round Trip And Reject Overflow.
 */
TEST(GnssTime, ExtremeValuesRoundTripAndRejectOverflow) {
    const auto minimum = GnssTime::from_gpst_ns(std::numeric_limits<std::int64_t>::min());
    const auto maximum = GnssTime::from_gpst_ns(std::numeric_limits<std::int64_t>::max());
    for (const auto time : {minimum, maximum}) {
        const auto week = time.week_tow();
        EXPECT_EQ(GnssTime::from_week_tow(week.week, week.tow_ns), time);
    }
    EXPECT_THROW(minimum.add_ns(-1), std::overflow_error);
    EXPECT_THROW(maximum.add_ns(1), std::overflow_error);
    EXPECT_THROW(maximum.difference_ns(minimum), std::overflow_error);
    EXPECT_THROW(minimum.difference_ns(maximum), std::overflow_error);
    EXPECT_THROW(GnssTime::from_week_tow(1, -1), std::invalid_argument);
    EXPECT_THROW(GnssTime::from_week_tow(1, kNanosecondsPerGpsWeek), std::invalid_argument);
    EXPECT_THROW(GnssTime::from_week_tow(std::numeric_limits<std::int64_t>::min(), 0),
                 std::overflow_error);
}

/**
 * @brief Verify affine Mapping Preserves Absolute Integer Time.
 */
TEST(ChronosClockMapper, AffineMappingPreservesAbsoluteIntegerTime) {
    const auto reference = GnssTime::from_week_tow(2400, 123456789);
    const ChronosClockMapper chronos(1000000000000000000LL, reference, 1000.25);
    EXPECT_EQ(chronos.map_to_gpst(1000000000000000000LL), reference);
    EXPECT_EQ(chronos.map_to_gpst(1000000000000000004LL).difference_ns(reference), 4001);
    EXPECT_EQ(chronos.map_to_gpst(999999999999999996LL).difference_ns(reference), -4001);
}

/**
 * @brief Verify rejects Invalid Scale And Unsafe Relative Range.
 */
TEST(ChronosClockMapper, RejectsInvalidScaleAndUnsafeRelativeRange) {
    const auto reference = GnssTime::from_gpst_ns(0);
    EXPECT_THROW(ChronosClockMapper(0, reference, 0.0), std::invalid_argument);
    EXPECT_THROW(ChronosClockMapper(0, reference, std::numeric_limits<double>::infinity()),
                 std::invalid_argument);
    const ChronosClockMapper chronos(0, reference, 1.0);
    EXPECT_THROW(chronos.map_to_gpst(std::numeric_limits<std::int64_t>::max()),
                 std::overflow_error);
    const ChronosClockMapper shifted(std::numeric_limits<std::int64_t>::min(), reference, 1.0);
    EXPECT_THROW(shifted.map_to_gpst(0), std::overflow_error);
    const ChronosClockMapper half(0, reference, 0.5);
    EXPECT_EQ(half.map_to_gpst(1).gpst_ns(), 1);
    EXPECT_EQ(half.map_to_gpst(-1).gpst_ns(), -1);
}

}
}
