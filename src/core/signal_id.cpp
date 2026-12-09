#include "navref/core/signal_id.hpp"

namespace navref {
namespace {

struct CatalogEntry {
    SignalId id;
    SignalDefinition definition;
};

// RINEX 4.02 observation code tables. Frequencies are nominal Hz.
constexpr CatalogEntry kCatalog[] = {
    {SignalId::GpsL1Ca, {Constellation::Gps, "1C", 1575420000.0, 0.0}},
    {SignalId::GpsL2Cm, {Constellation::Gps, "2S", 1227600000.0, 0.0}},
    {SignalId::GpsL2Cl, {Constellation::Gps, "2L", 1227600000.0, 0.0}},
    {SignalId::GpsL5I, {Constellation::Gps, "5I", 1176450000.0, 0.0}},
    {SignalId::GpsL5Q, {Constellation::Gps, "5Q", 1176450000.0, 0.0}},
    {SignalId::GalileoE1B, {Constellation::Galileo, "1B", 1575420000.0, 0.0}},
    {SignalId::GalileoE1C, {Constellation::Galileo, "1C", 1575420000.0, 0.0}},
    {SignalId::GalileoE5bI, {Constellation::Galileo, "7I", 1207140000.0, 0.0}},
    {SignalId::GalileoE5bQ, {Constellation::Galileo, "7Q", 1207140000.0, 0.0}},
    {SignalId::BeidouB1I, {Constellation::Beidou, "2I", 1561098000.0, 0.0}},
    {SignalId::BeidouB2I, {Constellation::Beidou, "7I", 1207140000.0, 0.0}},
    {SignalId::BeidouB1CData, {Constellation::Beidou, "1D", 1575420000.0, 0.0}},
    {SignalId::BeidouB1CPilot, {Constellation::Beidou, "1P", 1575420000.0, 0.0}},
    {SignalId::GlonassG1Ca, {Constellation::Glonass, "1C", 1602000000.0, 562500.0}},
    {SignalId::GlonassG2Ca, {Constellation::Glonass, "2C", 1246000000.0, 437500.0}},
    {SignalId::QzssL1Ca, {Constellation::Qzss, "1C", 1575420000.0, 0.0}},
    {SignalId::GalileoE5aI, {Constellation::Galileo, "5I", 1176450000.0, 0.0}},
    {SignalId::GalileoE5aQ, {Constellation::Galileo, "5Q", 1176450000.0, 0.0}},
    {SignalId::BeidouB3I, {Constellation::Beidou, "6I", 1268520000.0, 0.0}},
    {SignalId::BeidouB2aI, {Constellation::Beidou, "5D", 1176450000.0, 0.0}},
    {SignalId::BeidouB2aQ, {Constellation::Beidou, "5P", 1176450000.0, 0.0}},
    {SignalId::QzssL5I, {Constellation::Qzss, "5I", 1176450000.0, 0.0}},
    {SignalId::QzssL5Q, {Constellation::Qzss, "5Q", 1176450000.0, 0.0}},
};

} // namespace

std::optional<SignalDefinition> signal_definition(SignalId signal) noexcept {
    for (const auto& entry : kCatalog) {
        if (entry.id == signal) {
            return entry.definition;
        }
    }
    return std::nullopt;
}

std::optional<SignalId> signal_from_rinex(Constellation constellation,
                                          std::string_view suffix) noexcept {
    for (const auto& entry : kCatalog) {
        if (entry.definition.constellation == constellation &&
            entry.definition.rinex_suffix == suffix) {
            return entry.id;
        }
    }
    return std::nullopt;
}

std::optional<double> carrier_frequency_hz(SignalId signal,
                                            std::optional<int> frequency_channel) noexcept {
    const auto definition = signal_definition(signal);
    if (!definition) {
        return std::nullopt;
    }
    if (definition->channel_spacing_hz == 0.0) {
        // Channel numbers must not leak from another signal/decoder.
        return frequency_channel ? std::nullopt
                                 : std::optional<double>{definition->base_frequency_hz};
    }
    if (!frequency_channel || *frequency_channel < -7 || *frequency_channel > 6) {
        return std::nullopt;
    }
    return definition->base_frequency_hz + *frequency_channel * definition->channel_spacing_hz;
}

std::optional<double> wavelength_m(SignalId signal, std::optional<int> frequency_channel) noexcept {
    const auto frequency = carrier_frequency_hz(signal, frequency_channel);
    if (!frequency) {
        return std::nullopt;
    }
    return kSpeedOfLightMps / *frequency;
}

} // namespace navref
