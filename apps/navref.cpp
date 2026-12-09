#include "navref/core/version.hpp"
#include "navref/experiment/config.hpp"
#include "navref/experiment/manifest.hpp"

#include <CLI/CLI.hpp>
#include <fmt/format.h>

#include <exception>
#include <filesystem>
#include <string>

/**
 * @brief Run the infrastructure CLI without claiming navigation estimation.
 * @param argc Number of command-line arguments.
 * @param argv Command-line argument vector.
 * @return Zero on success, nonzero on argument, input or execution failure.
 */
int main(int argc, char** argv) {
    using namespace navref::experiment;
    CLI::App app{"Offline GNSS/INS reference navigation (infrastructure only)"};
    app.set_version_flag("--version", [] { return fmt::format("NavRef {}", navref::version()); });
    app.require_subcommand(0, 1);

    std::string validate_path;
    auto* validate = app.add_subcommand("validate", "Validate configuration and input availability");
    validate->add_option("--config", validate_path)->required();

    std::string inspect_path;
    auto* inspect = app.add_subcommand("inspect", "Identify input files without decoding");
    inspect->add_option("--config", inspect_path)->required();

    std::string prepare_path;
    std::string output_override;
    std::string log_override;
    auto* prepare = app.add_subcommand("prepare", "Prepare experiment metadata without solving");
    prepare->add_option("--config", prepare_path)->required();
    auto* output_option = prepare->add_option("--output-dir", output_override);
    auto* log_option = prepare->add_option("--log-level", log_override);

    CLI11_PARSE(app, argc, argv);
    try {
        if (*validate) {
            const auto config = load_config(validate_path);
            validate_inputs(config);
            fmt::print("Configuration and input availability validated; format not decoded.\n");
        } else if (*inspect) {
            const auto config = load_config(inspect_path);
            for (const auto& input : inspect_inputs(config)) {
                fmt::print("{} {} bytes sha256={}\n", input.role, input.size_bytes, input.sha256);
            }
        } else if (*prepare) {
            ConfigOverrides overrides;
            if (output_option->count()) {
                overrides.output_directory = std::filesystem::path(output_override);
            }
            if (log_option->count()) {
                overrides.log_level = parse_log_level(log_override);
            }
            const auto config = load_config(prepare_path, overrides);
            prepare_experiment(config);
            fmt::print("Prepared {} (no navigation solver executed)\n", config.output_directory.string());
        } else {
            fmt::print("{}", app.help());
        }
        return 0;
    } catch (const std::exception& error) {
        fmt::print(stderr, "NavRef: {}\n", error.what());
        return 1;
    }
}
