#include "navref/math/so3.hpp"
#include "navref/math/physical_constants.hpp"

#include <gtest/gtest.h>

#include <array>
#include <stdexcept>

namespace navref {
namespace {

/** @brief Verify skew matrix acts as the cross product. */
TEST(So3, SkewMatchesCrossProduct) {
    const Eigen::Vector3d a(1.0, 2.0, -3.0);
    const Eigen::Vector3d b(-4.0, 5.0, 6.0);
    EXPECT_TRUE((so3::skew(a) * b).isApprox(a.cross(b), 1e-14));
}

/** @brief Verify exponential and principal logarithm over small and large rotations. */
TEST(So3, ExpLogRoundTripAndSign) {
    const std::array<Eigen::Vector3d, 5> samples{{
        Eigen::Vector3d::Zero(), Eigen::Vector3d(1e-13, -2e-13, 3e-13),
        Eigen::Vector3d(1e-5, 2e-5, -3e-5), Eigen::Vector3d(0.2, -0.5, 0.7),
        Eigen::Vector3d(kPi - 1e-10, 0.0, 0.0)
    }};
    for (const auto& phi : samples) {
        const auto q = so3::exp(phi);
        EXPECT_NEAR(q.norm(), 1.0, 1e-14);
        EXPECT_LT((so3::log(q) - phi).norm(), 1e-13);
        Eigen::Quaterniond opposite = q;
        opposite.coeffs() *= -1.0;
        EXPECT_LT((so3::log(q) - so3::log(opposite)).norm(), 1e-14);
    }
    const Eigen::Quaterniond half_turn(0.0, -1.0, 0.0, 0.0);
    EXPECT_NEAR(so3::log(half_turn).x(), kPi, 1e-15);
    EXPECT_NEAR(so3::log(so3::exp(Eigen::Vector3d(1.5 * kPi, 0.0, 0.0))).x(),
                -0.5 * kPi, 1e-14);
}

/** @brief Verify right-local injection and difference in a non-identity orientation. */
TEST(So3, RightPerturbation) {
    const auto q = so3::exp(Eigen::Vector3d(0.3, 0.4, -0.5));
    const Eigen::Vector3d delta(0.01, -0.02, 0.03);
    const auto updated = so3::boxplus(q, delta);
    EXPECT_TRUE(updated.toRotationMatrix().isApprox(
        q.toRotationMatrix() * so3::exp(delta).toRotationMatrix(), 1e-14));
    EXPECT_LT((so3::boxminus(updated, q) - delta).norm(), 1e-14);
}

/** @brief Compare the right Jacobian to central differences of local rotation increments. */
TEST(So3, RightJacobianFiniteDifference) {
    const std::array<Eigen::Vector3d, 4> samples{{
        Eigen::Vector3d::Zero(), Eigen::Vector3d(1e-6, -2e-6, 3e-6),
        Eigen::Vector3d(0.2, -0.7, 0.5), Eigen::Vector3d(kPi - 1e-5, 0.0, 0.0)
    }};
    for (const auto& phi : samples) {
        const auto reference = so3::exp(phi);
        Eigen::Matrix3d numerical;
        constexpr double step = 1e-6;
        for (int column = 0; column < 3; ++column) {
            const Eigen::Vector3d delta = step * Eigen::Vector3d::Unit(column);
            numerical.col(column) =
                (so3::boxminus(so3::exp(phi + delta), reference) -
                 so3::boxminus(so3::exp(phi - delta), reference)) / (2.0 * step);
        }
        EXPECT_LT((so3::right_jacobian(phi) - numerical).norm(), 2e-9);
    }
}

/** @brief Verify invalid quaternion inputs are not silently normalized. */
TEST(So3, RejectNonUnitQuaternion) {
    EXPECT_THROW(so3::log(Eigen::Quaterniond(0.0, 0.0, 0.0, 0.0)),
                 std::invalid_argument);
    EXPECT_THROW(so3::log(Eigen::Quaterniond(2.0, 0.0, 0.0, 0.0)),
                 std::invalid_argument);
}

}
}
