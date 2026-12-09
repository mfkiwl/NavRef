#include "navref/experiment/config.hpp"
#include "navref/experiment/logger.hpp"
#include "navref/experiment/manifest.hpp"

#include <gtest/gtest.h>
#include <nlohmann/json.hpp>

#include <chrono>
#include <filesystem>
#include <fstream>
#include <sstream>
#include <stdexcept>
#include <string>

namespace navref::experiment {
namespace {

namespace fs = std::filesystem;

/**
 * @brief Write a small synthetic input or configuration.
 * @param path Destination path.
 * @param contents Text to write.
 * @throws std::runtime_error On output failure.
 */
void write_fixture(const fs::path& path, const std::string& contents) {
    std::ofstream stream(path, std::ios::binary);
    stream << contents;
    stream.close();
    if (!stream) {
        throw std::runtime_error("Fixture write failed");
    }
}

class ExperimentTest : public ::testing::Test {
protected:
    fs::path directory;

    /** @brief Reserve a unique temporary directory and create synthetic input files. */
    void SetUp() override {
        const auto stamp = std::chrono::steady_clock::now().time_since_epoch().count();
        for (int attempt = 0; attempt < 100; ++attempt) {
            const auto candidate = fs::temp_directory_path() /
                ("navref-test-" + std::to_string(stamp) + "-" + std::to_string(attempt));
            if (fs::create_directory(candidate)) {
                directory = candidate;
                break;
            }
        }
        ASSERT_FALSE(directory.empty());
        write_fixture(directory / "rover.ubx", "abc");
        write_fixture(directory / "nav.rnx", "synthetic nav");
        write_fixture(directory / "config.yaml", valid_yaml());
    }

    /** @brief Remove only the temporary directory reserved by this test. */
    void TearDown() override {
        if (!directory.empty()) {
            std::error_code ignored;
            fs::remove_all(directory, ignored);
        }
    }

    /**
     * @brief Provide a minimal valid schema v1 configuration.
     * @return YAML text with paths relative to the configuration file.
     */
    std::string valid_yaml() const {
        return "schema_version: 1\ninput:\n  rover: rover.ubx\n  navigation: nav.rnx\n"
               "output:\n  directory: result\n";
    }
};

/** @brief Verify defaults, path resolution and explicit overrides. */
TEST_F(ExperimentTest, ConfigurationDefaultsAndOverrides) {
    const auto config = load_config(directory / "config.yaml");
    EXPECT_EQ(config.rover, directory / "rover.ubx");
    EXPECT_EQ(config.output_directory, directory / "result");
    EXPECT_DOUBLE_EQ(config.elevation_mask_deg, 10.0);
    EXPECT_EQ(config.log_level, LogLevel::Info);
    ConfigOverrides overrides;
    overrides.output_directory = directory / "other";
    overrides.log_level = LogLevel::Debug;
    const auto changed = load_config(directory / "config.yaml", overrides);
    EXPECT_EQ(changed.output_directory, directory / "other");
    EXPECT_EQ(changed.log_level, LogLevel::Debug);
    EXPECT_NO_THROW(validate_inputs(config));
}

/** @brief Reject duplicate or unknown keys, unsupported modes and invalid numeric ranges. */
TEST_F(ExperimentTest, RejectInvalidSchema) {
    const auto path = directory / "config.yaml";
    for (const auto* suffix : {"schema_version: 1\n", "unexpected: 1\n",
                               "estimator: {mode: rtk}\n",
                               "gnss: {elevation_mask_deg: 90}\n",
                               "gnss: {elevation_mask_deg: .nan}\n"}) {
        write_fixture(path, valid_yaml() + suffix);
        EXPECT_THROW(static_cast<void>(load_config(path)), std::exception);
    }
}

/** @brief Verify missing input files fail availability validation. */
TEST_F(ExperimentTest, MissingInput) {
    const auto config = load_config(directory / "config.yaml");
    fs::remove(config.rover);
    EXPECT_THROW(validate_inputs(config), std::exception);
}

/** @brief Verify a known SHA-256 vector and path-independent experiment fingerprint. */
TEST_F(ExperimentTest, HashAndFingerprint) {
    auto config = load_config(directory / "config.yaml");
    const auto inputs = inspect_inputs(config);
    ASSERT_EQ(inputs.size(), 2u);
    EXPECT_EQ(inputs[0].size_bytes, 3u);
    EXPECT_EQ(inputs[0].sha256,
              "ba7816bf8f01cfea414140de5dae2223b00361a396177a9cb410ff61f20015ad");
    const auto first = experiment_fingerprint(config, inputs);
    config.output_directory = directory / "new-output";
    config.log_level = LogLevel::Trace;
    EXPECT_EQ(experiment_fingerprint(config, inputs), first);
    config.elevation_mask_deg = 15.0;
    EXPECT_NE(experiment_fingerprint(config, inputs), first);
    config.elevation_mask_deg = 10.0;
    write_fixture(config.rover, "abd");
    EXPECT_NE(experiment_fingerprint(config, inspect_inputs(config)), first);
}

/** @brief Verify preparation writes metadata only and rejects directory reuse. */
TEST_F(ExperimentTest, PrepareWithoutFakeSolution) {
    const auto config = load_config(directory / "config.yaml");
    prepare_experiment(config);
    std::ifstream stream(config.output_directory / "manifest.json");
    const auto manifest = nlohmann::json::parse(stream);
    EXPECT_EQ(manifest.at("status"), "prepared");
    EXPECT_EQ(manifest.at("algorithm_executed"), false);
    EXPECT_EQ(manifest.at("inputs").size(), 2u);
    EXPECT_TRUE(fs::is_regular_file(config.output_directory / "run.log"));
    EXPECT_FALSE(fs::exists(config.output_directory / "trajectory.csv"));
    const auto effective = load_config(config.output_directory / "config.yaml");
    EXPECT_EQ(effective.rover, config.rover);
    EXPECT_EQ(effective.output_directory, config.output_directory);
    EXPECT_THROW(prepare_experiment(config), std::exception);
}

/** @brief Verify severity filtering and JSON escaping. */
TEST(ExperimentLogger, FiltersAndEscapes) {
    std::ostringstream stream;
    Logger logger(stream, LogLevel::Info);
    logger.write(LogLevel::Debug, "test", "hidden");
    logger.write(LogLevel::Warning, "test", "line\nquote\"");
    const auto record = nlohmann::json::parse(stream.str());
    EXPECT_EQ(record.at("level"), "warning");
    EXPECT_EQ(record.at("message"), "line\nquote\"");
}

}
}
