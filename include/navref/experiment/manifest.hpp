#pragma once

#include "navref/experiment/config.hpp"

#include <cstdint>
#include <filesystem>
#include <string>
#include <string_view>
#include <vector>

namespace navref::experiment {

struct InputIdentity {
    std::string role;
    std::string format;
    std::filesystem::path path;
    std::uintmax_t size_bytes;
    std::string sha256;
};

[[nodiscard]] InputIdentity identify_input(std::string role, std::string format,
                                           const std::filesystem::path& path);
[[nodiscard]] std::vector<InputIdentity> inspect_inputs(const ExperimentConfig& config);
[[nodiscard]] std::string experiment_fingerprint(const ExperimentConfig& config,
                                                 const std::vector<InputIdentity>& inputs);
void prepare_experiment(const ExperimentConfig& config);

}
