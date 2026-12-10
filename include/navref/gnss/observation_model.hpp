#pragma once

#include "navref/core/observations.hpp"
#include "navref/gnss/oracle.hpp"
#include "navref/gnss/signal_bias_store.hpp"

#include <Eigen/Core>

#include <functional>
#include <optional>

namespace navref::gnss {

struct AntennaKinematics {
    Eigen::Vector3d position_ecef_m;
    Eigen::Vector3d velocity_ecef_mps;
};

struct ReceiverClock {
    double bias_m;
    double drift_mps;
};

/* Physical satellite state at the integer transmit epoch. Clock drift is
 * independently optional; no missing derivative is represented as zero. */
struct LinkSatelliteState {
    SatelliteId satellite;
    GnssTime time;
    Eigen::Vector3d position_ecef_m;
    Eigen::Vector3d velocity_ecef_mps;
    double clock_bias_s;
    std::optional<double> clock_drift_sps;
};

struct GpsLinkGeometry {
    GnssTime reception_time;
    AntennaKinematics antenna;
    LinkSatelliteState satellite;
    double transit_time_s;
    double transmit_fraction_s;
    Eigen::Vector3d satellite_position_at_reception_ecef_m;
    Eigen::Vector3d rotated_satellite_velocity_ecef_mps;
    Eigen::Vector3d line_of_sight_ecef;
    double range_m;
    double range_rate_mps;
    double light_time_denominator;
    Eigen::Vector3d range_position_gradient;
    double transmission_time_rate;
};

/* Existing broadcast adapter: retain its public provenance and native state. */
struct GpsSignalGeometry {
    GpsBroadcastEphemeris ephemeris;
    GnssTime reception_time;
    AntennaKinematics antenna;
    SatelliteState satellite;
    double transit_time_s;
    Eigen::Vector3d satellite_position_at_reception_ecef_m;
    Eigen::Vector3d rotated_satellite_velocity_ecef_mps;
    Eigen::Vector3d line_of_sight_ecef;
    double range_m;
    double range_rate_mps;
    double light_time_denominator;
    Eigen::Vector3d range_position_gradient;
    double transmission_time_rate;
};

enum class GeometryStatus { Success, InvalidInput, OrbitFailure, NonConvergence };

using LinkStateEvaluator = std::function<std::optional<LinkSatelliteState>(GnssTime)>;

struct LinkGeometryResult {
    GeometryStatus status;
    std::optional<GpsLinkGeometry> geometry;
};

[[nodiscard]] LinkGeometryResult solve_gps_link_geometry(
    SatelliteId satellite, GnssTime reception_time, const AntennaKinematics& antenna,
    const LinkStateEvaluator& evaluate);

struct GeometryResult {
    GeometryStatus status;
    std::optional<GpsSignalGeometry> geometry;
    std::optional<OrbitStatus> orbit_failure;
};

[[nodiscard]] GeometryResult solve_gps_geometry(
    const GpsBroadcastEphemeris& ephemeris, GnssTime reception_time,
    const AntennaKinematics& antenna);

struct PathCorrections {
    std::optional<double> ionosphere_l1_m;
    std::optional<double> troposphere_m;
    std::optional<double> ionosphere_l1_rate_mps;
    std::optional<double> troposphere_rate_mps;
    double other_code_m{0.0};
    double other_phase_m{0.0};
    double other_phase_rate_mps{0.0};
};

enum class ObservationStatus {
    Success, UnsupportedSignal, SatelliteMismatch, MissingMeasurement,
    InvalidInput, UnknownHealth, UnhealthySignal, MissingPathCorrection,
    MissingCodeBias, MissingAmbiguity, UnresolvedHalfCycle, CycleSlip,
    MissingClockDrift
};

struct ObservationJacobian {
    std::optional<Eigen::Vector3d> position;
    Eigen::Vector3d velocity{Eigen::Vector3d::Zero()};
    double clock_bias{0.0};
    double clock_drift{0.0};
    double ambiguity_cycles{0.0};
};

struct ScalarPrediction {
    double observed;
    double predicted;
    double residual;
    ObservationJacobian jacobian;
};

struct ObservationPrediction {
    ObservationStatus status;
    std::optional<ScalarPrediction> value;
};

/* Additive satellite code bias at geometry.satellite.time, and its derivative.
 * The product adapter is responsible for matching signal, datum and validity. */
struct LinkCodeBias {
    double range_bias_m;
    double rate_mps;
};

struct LinkObservationPrediction {
    ObservationPrediction pseudorange;
    ObservationPrediction carrier_phase;
    ObservationPrediction range_rate;
    bool clock_bias_held_fixed;
};

[[nodiscard]] LinkObservationPrediction predict_gps_link_observation(
    const GpsLinkGeometry& geometry, const GnssObservation& observation,
    const ReceiverClock& clock, const PathCorrections& corrections,
    SignalHealth health, const std::optional<LinkCodeBias>& code_bias,
    std::optional<double> ambiguity_cycles);

struct GpsObservationPrediction {
    ObservationPrediction pseudorange;
    ObservationPrediction carrier_phase;
    ObservationPrediction range_rate;
    std::optional<GpsCodeBias> code_bias;
};

[[nodiscard]] GpsObservationPrediction predict_gps_observation(
    const GpsSignalGeometry& geometry, const GnssObservation& observation,
    const ReceiverClock& clock, const PathCorrections& corrections,
    SignalHealth l5_health, const std::optional<L5BiasRecord>& l5_bias,
    std::optional<double> ambiguity_cycles);

}
