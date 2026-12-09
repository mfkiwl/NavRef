#pragma once

#include <filesystem>
#include <optional>
#include <string>
#include <string_view>

namespace navref::experiment {

enum class LogLevel { Error, Warning, Info, Debug, Trace };

struct ExperimentConfig {
    int schema_version{1};
    std::filesystem::path rover;
    std::filesystem::path navigation;
    double elevation_mask_deg{10.0};
    std::filesystem::path output_directory;
    LogLevel log_level{LogLevel::Info};
};

struct ConfigOverrides {
    std::optional<std::filesystem::path> output_directory;
    std::optional<LogLevel> log_level;
};

[[nodiscard]] LogLevel parse_log_level(std::string_view name);
[[nodiscard]] std::string_view log_level_name(LogLevel level);
[[nodiscard]] ExperimentConfig load_config(const std::filesystem::path& path,
                                            const ConfigOverrides& overrides = {});
void validate_inputs(const ExperimentConfig& config);

}
