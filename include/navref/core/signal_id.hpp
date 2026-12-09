#pragma once

#include <cstdint>
#include <optional>
#include <string_view>
#include <tuple>

namespace navref {

inline constexpr double kSpeedOfLightMps = 299792458.0;

enum class Constellation { Unknown, Gps, Glonass, Galileo, Beidou, Qzss, Sbas, Navic };

struct SatelliteId {
    Constellation constellation{Constellation::Unknown};
    std::uint16_t number{0};

    // Structural check only; constellation-specific ranges are decoder policy.
    [[nodiscard]] bool valid() const noexcept {
        return constellation != Constellation::Unknown && number != 0;
    }
    friend bool operator==(SatelliteId a, SatelliteId b) noexcept {
        return a.constellation == b.constellation && a.number == b.number;
    }
    friend bool operator<(SatelliteId a, SatelliteId b) noexcept {
        return std::tie(a.constellation, a.number) < std::tie(b.constellation, b.number);
    }
};

// RINEX signal suffixes distinguish tracking channels, even at one frequency.
// This is a deliberately limited initial catalog, not a complete RINEX parser.
enum class SignalId {
    Unknown,
    GpsL1Ca, GpsL2Cm, GpsL2Cl, GpsL5I, GpsL5Q,
    GalileoE1B, GalileoE1C, GalileoE5bI, GalileoE5bQ,
    BeidouB1I,
    // Value 11 was used by the removed legacy BeiDou B2I signal; do not reuse it.
    BeidouB1CData = 12, BeidouB1CPilot,
    GlonassG1Ca, GlonassG2Ca,
    QzssL1Ca,
    // Append entries to retain existing enumerator values.
    GalileoE5aI, GalileoE5aQ,
    BeidouB3I,
    BeidouB2aData, BeidouB2aPilot, // RINEX 5D / 5P
    QzssL5I, QzssL5Q
};

struct SignalDefinition {
    Constellation constellation;
    std::string_view rinex_suffix;
    double base_frequency_hz;
    double channel_spacing_hz; // zero for CDMA signals
};

[[nodiscard]] std::optional<SignalDefinition> signal_definition(SignalId signal) noexcept;
[[nodiscard]] std::optional<SignalId> signal_from_rinex(Constellation constellation,
                                                        std::string_view suffix) noexcept;
[[nodiscard]] std::optional<double> carrier_frequency_hz(
    SignalId signal, std::optional<int> frequency_channel = std::nullopt) noexcept;
[[nodiscard]] std::optional<double> wavelength_m(
    SignalId signal, std::optional<int> frequency_channel = std::nullopt) noexcept;

} // namespace navref
