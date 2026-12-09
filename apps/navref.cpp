#include "navref/core/version.hpp"

#include <CLI/CLI.hpp>
#include <fmt/format.h>

/**
 * @brief Run the NavRef CLI and handle help and version requests.
 * @param argc Number of command-line arguments.
 * @param argv Command-line argument vector.
 * @return Process exit code (zero on success).
 */
int main(int argc, char** argv) {
    CLI::App app{"Offline GNSS/INS reference navigation (infrastructure only)"};
    app.set_version_flag("--version", [] { return fmt::format("NavRef {}", navref::version()); });
    CLI11_PARSE(app, argc, argv);
    fmt::print("{}", app.help());
    return 0;
}
