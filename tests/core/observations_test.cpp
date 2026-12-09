#include "navref/core/observations.hpp"

#include <gtest/gtest.h>

#include <limits>
#include <string_view>

namespace navref {
namespace {

/**
 * @brief Verify same Frequency Does Not Imply Same Signal.
 */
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

/**
 * @brief Verify glonass Requires Explicit Valid Channel.
 */
TEST(SignalCatalog, GlonassRequiresExplicitValidChannel) {
    EXPECT_FALSE(carrier_frequency_hz(SignalId::GlonassG1Ca));
    EXPECT_FALSE(carrier_frequency_hz(SignalId::GlonassG1Ca, 7));
    EXPECT_FALSE(carrier_frequency_hz(SignalId::GlonassG1Ca, -8));
    EXPECT_FALSE(carrier_frequency_hz(SignalId::GpsL1Ca, 0));
    EXPECT_EQ(carrier_frequency_hz(SignalId::GlonassG1Ca, -7), 1598062500.0);
    EXPECT_EQ(carrier_frequency_hz(SignalId::GlonassG2Ca, 6), 1248625000.0);
}

/**
 * @brief Verify extended Signals Round Trip With Nominal Frequencies.
 */
TEST(SignalCatalog, ExtendedSignalsRoundTripWithNominalFrequencies) {
    struct ExpectedSignal {
        SignalId id;
        Constellation constellation;
        std::string_view suffix;
        double frequency_hz;
    };
    const ExpectedSignal expected[] = {
        {SignalId::GalileoE5aI, Constellation::Galileo, "5I", 1176450000.0},
        {SignalId::GalileoE5aQ, Constellation::Galileo, "5Q", 1176450000.0},
        {SignalId::BeidouB3I, Constellation::Beidou, "6I", 1268520000.0},
        {SignalId::BeidouB2aData, Constellation::Beidou, "5D", 1176450000.0},
        {SignalId::BeidouB2aPilot, Constellation::Beidou, "5P", 1176450000.0},
        {SignalId::QzssL5I, Constellation::Qzss, "5I", 1176450000.0},
        {SignalId::QzssL5Q, Constellation::Qzss, "5Q", 1176450000.0},
    };

    for (const auto& entry : expected) {
        SCOPED_TRACE(static_cast<int>(entry.id));
        const auto definition = signal_definition(entry.id);
        ASSERT_TRUE(definition);
        EXPECT_EQ(definition->constellation, entry.constellation);
        EXPECT_EQ(definition->rinex_suffix, entry.suffix);
        EXPECT_DOUBLE_EQ(definition->base_frequency_hz, entry.frequency_hz);
        EXPECT_DOUBLE_EQ(definition->channel_spacing_hz, 0.0);
        EXPECT_EQ(signal_from_rinex(entry.constellation, entry.suffix), entry.id);
        const auto frequency = carrier_frequency_hz(entry.id);
        ASSERT_TRUE(frequency);
        EXPECT_DOUBLE_EQ(*frequency, entry.frequency_hz);
        const auto wavelength = wavelength_m(entry.id);
        ASSERT_TRUE(wavelength);
        EXPECT_NEAR(*wavelength, 299792458.0 / entry.frequency_hz, 1e-12);
        EXPECT_FALSE(carrier_frequency_hz(entry.id, 0));

        GnssObservation observation;
        observation.satellite = {entry.constellation, 1};
        observation.signal = entry.id;
        EXPECT_TRUE(observation.has_supported_signal());
    }
}

/**
 * @brief Verify b2a Data And Pilot Use Distinct Rinex Codes.
 */
TEST(SignalCatalog, B2aDataAndPilotUseDistinctRinexCodes) {
    EXPECT_NE(SignalId::BeidouB2aData, SignalId::BeidouB2aPilot);
    EXPECT_EQ(signal_from_rinex(Constellation::Beidou, "5D"), SignalId::BeidouB2aData);
    EXPECT_EQ(signal_from_rinex(Constellation::Beidou, "5P"), SignalId::BeidouB2aPilot);
    EXPECT_FALSE(signal_from_rinex(Constellation::Beidou, "5I"));
    EXPECT_FALSE(signal_from_rinex(Constellation::Beidou, "5Q"));
    EXPECT_EQ(signal_from_rinex(Constellation::Galileo, "5I"), SignalId::GalileoE5aI);
    EXPECT_EQ(signal_from_rinex(Constellation::Qzss, "5I"), SignalId::QzssL5I);
}

/**
 * @brief Verify removed Legacy Beidou B2i Is Not Recognized.
 */
TEST(SignalCatalog, RemovedLegacyBeidouB2iIsNotRecognized) {
    EXPECT_FALSE(signal_from_rinex(Constellation::Beidou, "7I"));
    /* Do not reinterpret the removed enumerator as a different signal. */
    const auto removed_signal = static_cast<SignalId>(11);
    EXPECT_FALSE(signal_definition(removed_signal));
    EXPECT_FALSE(carrier_frequency_hz(removed_signal));
    EXPECT_FALSE(wavelength_m(removed_signal));
    /* Galileo E5b I remains supported. */
    EXPECT_EQ(signal_from_rinex(Constellation::Galileo, "7I"), SignalId::GalileoE5bI);
    /* Retain the numbering of all remaining signal identities. */
    EXPECT_EQ(static_cast<int>(SignalId::BeidouB1CData), 12);
    EXPECT_EQ(static_cast<int>(SignalId::BeidouB2aData), 20);
    EXPECT_EQ(static_cast<int>(SignalId::BeidouB2aPilot), 21);
    EXPECT_EQ(static_cast<int>(SignalId::QzssL5Q), 23);
}

/**
 * @brief Verify missing Invalid And Valid Zero Are Different.
 */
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

/**
 * @brief Verify satellite And Signal Must Match.
 */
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

/**
 * @brief Verify unresolved Time Is Not Gps Epoch.
 */
TEST(Observations, UnresolvedTimeIsNotGpsEpoch) {
    MeasurementTime time;
    EXPECT_FALSE(time.resolved());
    time.gpst = GnssTime::from_gpst_ns(0);
    EXPECT_FALSE(time.resolved());
    time.quality = SyncQuality::NativeGpst;
    EXPECT_TRUE(time.resolved());
}

/**
 * @brief Verify completeness Does Not Imply Alignment.
 */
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

}
}
