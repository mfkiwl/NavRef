#pragma once

#include "navref/core/gnss_time.hpp"
#include "navref/core/signal_id.hpp"

#include <array>
#include <cmath>
#include <cstdint>
#include <optional>
#include <string>
#include <vector>

namespace navref {

enum class MeasurementStatus { Missing, Invalid, Valid };

/** Units follow the containing field; invalid raw values may be retained for diagnostics. */
struct ScalarMeasurement {
    std::optional<double> value;
    MeasurementStatus status{MeasurementStatus::Missing};
    std::optional<double> standard_deviation;

    /**
     * @brief Check whether the scalar is available for physical models.
     * @return True for a valid, present and finite measurement.
     */
    [[nodiscard]] bool usable() const noexcept {
        return status == MeasurementStatus::Valid && value && std::isfinite(*value);
    }
    /**
     * @brief Check whether a usable standard deviation is present.
     * @return True for a finite, strictly positive standard deviation.
     */
    [[nodiscard]] bool has_valid_stddev() const noexcept {
        return standard_deviation && std::isfinite(*standard_deviation) &&
               *standard_deviation > 0.0;
    }
};

struct SourceLocation {
    std::string source_id;
    std::optional<std::uint64_t> byte_offset;
    std::optional<std::uint64_t> sequence;
};

enum class SyncQuality { Unresolved, NativeGpst, Calibrated, Approximate };

struct MeasurementTime {
    std::optional<GnssTime> gpst;
    SyncQuality quality{SyncQuality::Unresolved};
    std::string clock_domain;
    std::optional<std::int64_t> native_tick;
    std::optional<std::uint64_t> clock_segment;
    std::optional<double> uncertainty_s;
    std::optional<GnssTime> arrival_gpst;

    /**
     * @brief Check whether a measurement has an assigned GPST time.
     * @return True for a present time and non-unresolved synchronization quality.
     */
    [[nodiscard]] bool resolved() const noexcept {
        return gpst.has_value() && quality != SyncQuality::Unresolved;
    }
};

struct PhaseTracking {
    std::optional<std::uint64_t> arc_id;
    std::optional<double> lock_time_s;
    std::optional<bool> half_cycle_resolved;
    std::optional<bool> half_cycle_subtracted;
    std::optional<bool> cycle_slip;
};

struct GnssObservation {
    SatelliteId satellite;
    SignalId signal{SignalId::Unknown};
    std::optional<int> frequency_channel;
    ScalarMeasurement pseudorange_m;
    ScalarMeasurement carrier_phase_cycles;
    ScalarMeasurement doppler_hz;
    ScalarMeasurement cn0_dbhz;
    PhaseTracking tracking;
    /* Decoder provenance only; not interpreted by estimators. */
    std::optional<std::uint32_t> native_signal_id;
    SourceLocation source;

    /**
     * @brief Check structural satellite/signal compatibility and frequency availability.
     * @return True if the satellite, signal and optional FDMA channel are compatible.
     */
    [[nodiscard]] bool has_supported_signal() const noexcept {
        const auto definition = signal_definition(signal);
        return satellite.valid() && definition &&
               definition->constellation == satellite.constellation &&
               carrier_frequency_hz(signal, frequency_channel).has_value();
    }
};

struct GnssEpoch {
    std::string receiver_id;
    MeasurementTime measurement_time;
    std::optional<std::int64_t> native_gps_week;
    std::optional<double> native_tow_s;
    std::optional<bool> receiver_clock_valid;
    std::optional<bool> receiver_clock_reset;
    SourceLocation source;
    std::vector<GnssObservation> observations;
};

enum class ImuFrame { Unknown, NativeSensor, Body };
enum class RateSemantics { Unknown, Instantaneous, IntervalAverage };

struct ImuAxis {
    ScalarMeasurement measurement;
    MeasurementTime measurement_time; /* Independent channel timestamp. */
    std::optional<bool> clipped;
    SourceLocation source;
};

using ImuAxes = std::array<ImuAxis, 3>;

/** Rate samples only; integrated increments use ImuIncrement. */
struct ImuSample {
    std::string sensor_id;
    MeasurementTime measurement_time;
    ImuFrame frame{ImuFrame::Unknown};
    RateSemantics semantics{RateSemantics::Unknown};
    std::optional<GnssTime> interval_start; /* Required for aligned interval averages. */
    ImuAxes angular_rate_radps;
    ImuAxes specific_force_mps2;

    /**
     * @brief Check whether all six IMU axis measurements are usable.
     * @return True if all angular rate and specific force axes are usable.
     * @note Completeness alone does not establish synchronization or integration eligibility.
     */
    [[nodiscard]] bool has_complete_measurements() const noexcept {
        for (std::size_t i = 0; i < 3; ++i) {
            if (!angular_rate_radps[i].measurement.usable() ||
                !specific_force_mps2[i].measurement.usable()) {
                return false;
            }
        }
        return true;
    }
};

struct ImuIncrement {
    std::string sensor_id;
    ImuFrame frame{ImuFrame::Unknown};
    std::optional<GnssTime> interval_start;
    std::optional<GnssTime> interval_end;
    ImuAxes delta_angle_rad;
    ImuAxes delta_velocity_mps;
};

}
