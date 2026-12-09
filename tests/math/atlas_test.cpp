#include "navref/math/atlas.hpp"
#include "navref/math/physical_constants.hpp"

#include <Eigen/LU>
#include <gtest/gtest.h>

#include <array>
#include <limits>
#include <stdexcept>

namespace navref {
namespace {

/** @brief Verify known equatorial and polar WGS84 coordinates. */
TEST(Atlas, EquatorAndPoles) {
    EXPECT_TRUE(atlas::geodetic_to_ecef({0.0, 0.0, 0.0}).isApprox(
        Eigen::Vector3d(kWgs84SemiMajorAxisM, 0.0, 0.0), 1e-15));
    const auto north = atlas::geodetic_to_ecef({kPi / 2.0, 1.0, 0.0});
    EXPECT_DOUBLE_EQ(north.x(), 0.0);
    EXPECT_NEAR(north.z(), kWgs84SemiMinorAxisM, 1e-8);
    const auto south = atlas::ecef_to_geodetic({0.0, 0.0, -kWgs84SemiMinorAxisM - 100.0});
    EXPECT_DOUBLE_EQ(south.latitude_rad, -kPi / 2.0);
    EXPECT_DOUBLE_EQ(south.longitude_rad, 0.0);
    EXPECT_NEAR(south.ellipsoidal_height_m, 100.0, 1e-8);
}

/** @brief Verify geodetic/ECEF round trips near Earth and at satellite altitude. */
TEST(Atlas, GeodeticRoundTrip) {
    const std::array<atlas::GeodeticPosition, 6> samples{{
        {0.54, 2.12, 15.0}, {-0.73, -2.1, -350.0},
        {kPi / 2.0 - 1e-9, 0.8, 100.0}, {-kPi / 2.0 + 1e-9, -0.9, 50.0},
        {0.0, kPi, 0.0}, {0.6, -1.7, 20200000.0}
    }};
    for (const auto& input : samples) {
        const auto ecef = atlas::geodetic_to_ecef(input);
        const auto output = atlas::ecef_to_geodetic(ecef);
        EXPECT_NEAR(output.latitude_rad, input.latitude_rad, 2e-13);
        EXPECT_NEAR(output.longitude_rad, input.longitude_rad, 2e-13);
        EXPECT_NEAR(output.ellipsoidal_height_m, input.ellipsoidal_height_m, 2e-8);
        EXPECT_LT((atlas::geodetic_to_ecef(output) - ecef).norm(), 5e-7);
    }
}

/** @brief Verify local axes, handedness, origin translation and reverse transformation. */
TEST(Atlas, LocalFrameAndRotation) {
    const atlas::GeodeticPosition origin{0.5, -1.0, 75.0};
    const atlas::LocalFrame frame(origin);
    const auto rotation = atlas::rotation_ecef_to_enu(origin);
    EXPECT_TRUE((rotation * rotation.transpose()).isApprox(Eigen::Matrix3d::Identity(), 1e-14));
    EXPECT_NEAR(rotation.determinant(), 1.0, 1e-14);
    const Eigen::Vector3d enu(15.0, -20.0, 4.0);
    const Eigen::Vector3d ned(-20.0, 15.0, -4.0);
    const auto ecef = frame.enu_to_ecef(enu);
    EXPECT_LT((frame.ecef_to_enu(ecef) - enu).norm(), 1e-8);
    EXPECT_LT((frame.ecef_to_ned(ecef) - ned).norm(), 1e-8);
    EXPECT_LT((frame.ned_to_ecef(ned) - ecef).norm(), 1e-8);
    EXPECT_LT(frame.ecef_to_enu(atlas::geodetic_to_ecef(origin)).norm(), 1e-10);
    const auto equator = atlas::rotation_ecef_to_enu({0.0, 0.0, 0.0});
    EXPECT_TRUE((equator * Eigen::Vector3d::UnitX()).isApprox(Eigen::Vector3d::UnitZ()));
    EXPECT_TRUE((equator * Eigen::Vector3d::UnitY()).isApprox(Eigen::Vector3d::UnitX()));
}

/** @brief Verify invalid coordinates and ambiguous interior positions are rejected. */
TEST(Atlas, RejectInvalidCoordinates) {
    EXPECT_THROW(atlas::ecef_to_geodetic(Eigen::Vector3d::Zero()), std::invalid_argument);
    EXPECT_THROW(atlas::geodetic_to_ecef({kPi, 0.0, 0.0}), std::invalid_argument);
    EXPECT_THROW(atlas::ecef_to_geodetic(
        {0.0, 0.0, std::numeric_limits<double>::infinity()}), std::invalid_argument);
}

}
}
