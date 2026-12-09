#include "navref/experiment/config.hpp"

#include <yaml-cpp/yaml.h>

#include <cmath>
#include <fstream>
#include <initializer_list>
#include <set>
#include <stdexcept>

namespace navref::experiment {
namespace {

/**
 * @brief Reject invalid mapping shapes, unknown keys and duplicate keys.
 * @param node YAML mapping to check.
 * @param allowed Accepted keys at this level.
 * @param context Configuration section name for error messages.
 * @throws std::runtime_error If the mapping is invalid.
 */
void check_keys(const YAML::Node& node, std::initializer_list<std::string_view> allowed,
                std::string_view context) {
    if (!node.IsMap()) {
        throw std::runtime_error(std::string(context) + " must be a mapping");
    }
    std::set<std::string> seen;
    for (const auto& entry : node) {
        if (!entry.first.IsScalar()) {
            throw std::runtime_error(std::string(context) + " has a non-scalar key");
        }
        const auto key = entry.first.as<std::string>();
        if (!seen.insert(key).second) {
            throw std::runtime_error(std::string(context) + ": duplicate key " + key);
        }
        bool known = false;
        for (const auto candidate : allowed) {
            known |= key == candidate;
        }
        if (!known) {
            throw std::runtime_error(std::string(context) + ": unknown key " + key);
        }
    }
}

/**
 * @brief Read a mandatory nonempty scalar string.
 * @param node YAML value.
 * @param name Field name for diagnostics.
 * @return Scalar text.
 * @throws std::runtime_error If the value is absent or not a nonempty scalar.
 */
std::string required_string(const YAML::Node& node, std::string_view name) {
    if (!node.IsScalar() || node.Scalar().empty()) {
        throw std::runtime_error(std::string(name) + " must be a nonempty scalar");
    }
    const auto value = node.Scalar();
    if (value.find('\0') != std::string::npos) {
        throw std::runtime_error(std::string(name) + " contains a null character");
    }
    return value;
}

/**
 * @brief Resolve a path relative to a specified base directory.
 * @param value Path from configuration or CLI.
 * @param base Directory used for relative paths.
 * @return Absolute lexically normalized path.
 * @throws std::runtime_error If the path is empty.
 */
std::filesystem::path resolve_path(const std::filesystem::path& value,
                                   const std::filesystem::path& base) {
    if (value.empty()) {
        throw std::runtime_error("Empty configuration path");
    }
    return std::filesystem::absolute(base / value).lexically_normal();
}

/**
 * @brief Check the only supported estimator/observation selection in schema v1.
 * @param root Root YAML mapping.
 * @throws std::runtime_error If the requested selection is unsupported.
 */
void check_selection(const YAML::Node& root) {
    const auto estimator = root["estimator"];
    if (estimator) {
        check_keys(estimator, {"mode", "backend"}, "estimator");
        if ((estimator["mode"] && required_string(estimator["mode"], "estimator.mode") != "spp") ||
            (estimator["backend"] && required_string(estimator["backend"], "estimator.backend") != "wls")) {
            throw std::runtime_error("Only the planned spp/wls configuration is accepted");
        }
    }
    const auto gnss = root["gnss"];
    if (gnss) {
        check_keys(gnss, {"systems", "signals", "observations", "elevation_mask_deg"}, "gnss");
        if (gnss["systems"] && (!gnss["systems"].IsSequence() || gnss["systems"].size() != 1 ||
            required_string(gnss["systems"][0], "gnss.systems") != "GPS")) {
            throw std::runtime_error("Schema v1 accepts only systems: [GPS]");
        }
        if (gnss["signals"] && (!gnss["signals"].IsSequence() || gnss["signals"].size() != 1 ||
            required_string(gnss["signals"][0], "gnss.signals") != "GPS_L1_CA")) {
            throw std::runtime_error("Schema v1 accepts only signals: [GPS_L1_CA]");
        }
        const auto observations = gnss["observations"];
        if (observations && (!observations.IsSequence() || observations.size() != 2 ||
            required_string(observations[0], "gnss.observations") != "pseudorange" ||
            required_string(observations[1], "gnss.observations") != "doppler")) {
            throw std::runtime_error("Schema v1 accepts observations: [pseudorange, doppler]");
        }
    }
}

}

/**
 * @brief Parse a supported log severity threshold.
 * @param name Lowercase severity name.
 * @return Log level.
 * @throws std::invalid_argument If the name is unsupported.
 */
LogLevel parse_log_level(std::string_view name) {
    if (name == "error") return LogLevel::Error;
    if (name == "warning") return LogLevel::Warning;
    if (name == "info") return LogLevel::Info;
    if (name == "debug") return LogLevel::Debug;
    if (name == "trace") return LogLevel::Trace;
    throw std::invalid_argument("Unknown log level: " + std::string(name));
}

/**
 * @brief Obtain the canonical lowercase log-level name.
 * @param level Severity value.
 * @return Static severity name.
 * @throws std::invalid_argument If the enum value is unsupported.
 */
std::string_view log_level_name(LogLevel level) {
    switch (level) {
        case LogLevel::Error: return "error";
        case LogLevel::Warning: return "warning";
        case LogLevel::Info: return "info";
        case LogLevel::Debug: return "debug";
        case LogLevel::Trace: return "trace";
    }
    throw std::invalid_argument("Invalid log level");
}

/**
 * @brief Load and validate schema v1 and apply explicit CLI overrides.
 * @param path YAML configuration file.
 * @param overrides Optional output path and log-level overrides.
 * @return Typed effective configuration; YAML paths relative to file, CLI paths to cwd.
 * @throws std::exception If parsing, validation or path resolution fails.
 */
ExperimentConfig load_config(const std::filesystem::path& path, const ConfigOverrides& overrides) {
    const auto absolute = std::filesystem::absolute(path);
    const auto documents = YAML::LoadAllFromFile(absolute.string());
    if (documents.size() != 1) {
        throw std::runtime_error("Exactly one YAML document is required");
    }
    const auto root = documents.front();
    check_keys(root, {"schema_version", "input", "gnss", "estimator", "output"}, "root");
    if (required_string(root["schema_version"], "schema_version") != "1") {
        throw std::runtime_error("Unsupported schema_version");
    }
    check_keys(root["input"], {"rover", "navigation"}, "input");
    check_keys(root["output"], {"directory", "reference_point", "log_level"}, "output");
    check_selection(root);

    ExperimentConfig config;
    const auto base = absolute.parent_path();
    config.rover = resolve_path(required_string(root["input"]["rover"], "input.rover"), base);
    config.navigation = resolve_path(required_string(root["input"]["navigation"], "input.navigation"), base);
    config.output_directory = resolve_path(
        required_string(root["output"]["directory"], "output.directory"), base);
    if (root["gnss"] && root["gnss"]["elevation_mask_deg"]) {
        config.elevation_mask_deg = root["gnss"]["elevation_mask_deg"].as<double>();
    }
    if (!std::isfinite(config.elevation_mask_deg) || config.elevation_mask_deg < 0.0 ||
        config.elevation_mask_deg >= 90.0) {
        throw std::runtime_error("gnss.elevation_mask_deg must be in [0, 90)");
    }
    if (root["output"]["reference_point"] &&
        required_string(root["output"]["reference_point"], "output.reference_point") != "antenna") {
        throw std::runtime_error("Schema v1 accepts only antenna reference point");
    }
    if (root["output"]["log_level"]) {
        config.log_level = parse_log_level(required_string(root["output"]["log_level"], "output.log_level"));
    }
    if (overrides.output_directory) {
        config.output_directory = resolve_path(*overrides.output_directory, std::filesystem::current_path());
    }
    if (overrides.log_level) {
        config.log_level = *overrides.log_level;
    }
    return config;
}

/**
 * @brief Verify the configured inputs are readable regular files.
 * @param config Effective configuration.
 * @throws std::runtime_error If either file is absent, empty or unreadable.
 * @note This does not validate UBX or RINEX content.
 */
void validate_inputs(const ExperimentConfig& config) {
    for (const auto* path : {&config.rover, &config.navigation}) {
        if (!std::filesystem::is_regular_file(*path) || std::filesystem::file_size(*path) == 0 ||
            !std::ifstream(*path, std::ios::binary)) {
            throw std::runtime_error("Input must be a readable nonempty regular file: " + path->string());
        }
    }
}

}
