#include "navref/core/version.hpp"

#include <Eigen/Core>
#include <fmt/format.h>
#include <gtest/gtest.h>
#include <yaml-cpp/yaml.h>

TEST(BuildInfrastructure, ExposesProjectVersion) {
    EXPECT_FALSE(navref::version().empty());
    EXPECT_EQ(fmt::format("NavRef {}", navref::version()),
              std::string("NavRef ") + std::string(navref::version()));
}

TEST(BuildInfrastructure, EigenFixedSizeMatrix) {
    const Eigen::Vector3d vector(1.0, 2.0, 3.0);
    EXPECT_DOUBLE_EQ(vector.squaredNorm(), 14.0);
}

TEST(BuildInfrastructure, ParsesYaml) {
    const auto config = YAML::Load("schema_version: 1\n");
    EXPECT_EQ(config["schema_version"].as<int>(), 1);
}
