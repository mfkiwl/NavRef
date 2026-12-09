#include "navref/core/observations.hpp"

#include <gtest/gtest.h>

#include <limits>

namespace navref {
namespace {

TEST(SignalCatalog, SameFrequencyDoesNotImplySameSignal) {
    EXPECT_NE(SignalId::GpsL2Cm, SignalId::GpsL2Cl);
    EXPECT_EQ(carrier_frequency_hz(SignalId::GpsL2Cm),
              carrier_frequency_hz(SignalId::GpsL2Cl));
    EXPECT_EQ(signal_from_rinex(Constellation::Gps, "1C"), SignalId::GpsL1Ca);
    EXPECT_EQ(signal_from_rinex(Constellation::Galileo, "1C"), SignalId::GalileoE1C);
    EXPECT_FALSE(signal_from_rinex(Constellation::Gps, "9X"));
    EXPECT_FALSE(carrier_frequency_hz(SignalId::Unknown));
    ASSERT_TRUE(wavelength_m(SignalId::GpsL1Ca));
    EXPECT_NEAR(*wavelength_m(SignalId::GpsL1Ca), 0.190293672798, 1e-12);
}

TEST(SignalCatalog, GlonassRequiresExplicitValidChannel) {
    EXPECT_FALSE(carrier_frequency_hz(SignalId::GlonassG1Ca));
    EXPECT_FALSE(carrier_frequency_hz(SignalId::GlonassG1Ca, 7));
    EXPECT_FALSE(carrier_frequency_hz(SignalId::GlonassG1Ca, -8));
    EXPECT_FALSE(carrier_frequency_hz(SignalId::GpsL1Ca, 0));
    EXPECT_EQ(carrier_frequency_hz(SignalId::GlonassG1Ca, -7), 1598062500.0);
    EXPECT_EQ(carrier_frequency_hz(SignalId::GlonassG2Ca, 6), 1248625000.0);
}

TEST(Observations, MissingInvalidAndValidZeroAreDifferent) {
    ScalarMeasurement measurement;
    EXPECT_FALSE(measurement.usable());
    measurement.value = 0.0;
    measurement.status = MeasurementStatus::Invalid;
    EXPECT_FALSE(measurement.usable());
    measurement.status = MeasurementStatus::Valid;
    EXPECT_TRUE(measurement.usable());
    measurement.value = std::numeric_limits<double>::quiet_NaN();
    EXPECT_FALSE(measurement.usable());
    measurement.standard_deviation = -1.0;
    EXPECT_FALSE(measurement.has_valid_stddev());
    measurement.standard_deviation = 0.1;
    EXPECT_TRUE(measurement.has_valid_stddev());
}

TEST(Observations, SatelliteAndSignalMustMatch) {
    GnssObservation observation;
    observation.satellite = {Constellation::Gps, 1};
    observation.signal = SignalId::GalileoE1C;
    EXPECT_FALSE(observation.has_supported_signal());
    observation.signal = SignalId::GpsL1Ca;
    EXPECT_TRUE(observation.has_supported_signal());
    observation.satellite.number = 0;
    EXPECT_FALSE(observation.has_supported_signal());
}

TEST(Observations, UnresolvedTimeIsNotGpsEpoch) {
    MeasurementTime time;
    EXPECT_FALSE(time.resolved());
    time.gpst = GnssTime::from_gpst_ns(0);
    EXPECT_FALSE(time.resolved());
    time.quality = SyncQuality::NativeGpst;
    EXPECT_TRUE(time.resolved());
}

TEST(ImuSample, CompletenessDoesNotImplyAlignment) {
    ImuSample sample;
    EXPECT_FALSE(sample.has_complete_measurements());
    for (auto* axes : {&sample.angular_rate_radps, &sample.specific_force_mps2}) {
        for (auto& axis : *axes) {
            axis.measurement = {0.0, MeasurementStatus::Valid, std::nullopt};
        }
    }
    EXPECT_TRUE(sample.has_complete_measurements());
    EXPECT_FALSE(sample.measurement_time.resolved());
    EXPECT_EQ(sample.semantics, RateSemantics::Unknown);
    sample.angular_rate_radps[1].measurement.status = MeasurementStatus::Invalid;
    EXPECT_FALSE(sample.has_complete_measurements());
}

} // namespace
} // namespace navref
