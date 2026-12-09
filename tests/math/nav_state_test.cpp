#include "navref/core/nav_state.hpp"
#include "navref/math/numerical.hpp"
#include "navref/math/so3.hpp"

#include <gtest/gtest.h>

#include <stdexcept>

namespace navref {
namespace {

/** @brief Verify the 15D product-manifold increment order and local inverse. */
TEST(NavState, BoxplusBoxminus) {
    NavState state;
    state.position_ecef_m = Eigen::Vector3d(6378137.0, 100.0, 50.0);
    state.attitude_body_to_ecef = so3::exp(Eigen::Vector3d(0.2, 0.4, -0.5));
    const InsErrorState delta = InsErrorState::LinSpaced(15, 0.01, 0.15);
    const auto updated = boxplus(state, delta);
    EXPECT_LT((boxminus(updated, state) - delta).norm(), 1e-9);
    EXPECT_LT((updated.velocity_ecef_mps - delta.segment<3>(3)).norm(), 1e-14);
    EXPECT_LT((updated.gyroscope_bias_radps - delta.segment<3>(9)).norm(), 1e-14);
}

/** @brief Verify the reset Jacobian and preservation of covariance cross-block terms. */
TEST(NavState, ResetJacobianAndCrossCovariance) {
    InsErrorState correction = InsErrorState::Zero();
    correction.segment<3>(6) = Eigen::Vector3d(0.1, -0.2, 0.3);
    const auto G = error_reset_jacobian(correction);
    const auto Jr = so3::right_jacobian(correction.segment<3>(6));
    EXPECT_TRUE((G.block<3, 3>(6, 6).isApprox(Jr)));
    InsErrorCovariance covariance = InsErrorCovariance::Identity();
    covariance.block<3, 3>(0, 6) = 0.2 * Eigen::Matrix3d::Identity();
    covariance.block<3, 3>(6, 0) = covariance.block<3, 3>(0, 6).transpose();
    const InsErrorCovariance transformed = G * covariance * G.transpose();
    EXPECT_TRUE((transformed.block<3, 3>(0, 6).isApprox(0.2 * Jr.transpose())));
}

/** @brief Verify a lever-arm model's analytical position and attitude Jacobians. */
TEST(Numerical, LeverArmJacobian) {
    NavState state;
    state.position_ecef_m = Eigen::Vector3d(6378137.0, 100.0, 50.0);
    state.attitude_body_to_ecef = so3::exp(Eigen::Vector3d(0.1, -0.4, 0.6));
    const Eigen::Vector3d lever_arm(0.2, -0.5, 1.0);
    const NavStateModel model = [lever_arm](const NavState& nominal) -> Eigen::VectorXd {
        return nominal.position_ecef_m + nominal.attitude_body_to_ecef * lever_arm;
    };
    const auto H = numerical_jacobian(model, state, InsErrorState::Constant(1e-3));
    Eigen::Matrix<double, 3, 15> analytical = Eigen::Matrix<double, 3, 15>::Zero();
    analytical.block<3, 3>(0, 0) = Eigen::Matrix3d::Identity();
    analytical.block<3, 3>(0, 6) =
        -state.attitude_body_to_ecef.toRotationMatrix() * so3::skew(lever_arm);
    EXPECT_LT((H - analytical).norm(), 2e-6);
}

/** @brief Distinguish symmetric PSD, singular PSD, indefinite and asymmetric matrices. */
TEST(Numerical, CovarianceInspection) {
    Eigen::MatrixXd covariance = Eigen::MatrixXd::Identity(3, 3);
    EXPECT_TRUE(inspect_covariance(covariance, 1e-12, 1e-12).positive_semidefinite);
    covariance(0, 0) = 0.0;
    EXPECT_TRUE(inspect_covariance(covariance, 1e-12, 1e-12).positive_semidefinite);
    covariance(0, 0) = -0.1;
    const auto indefinite = inspect_covariance(covariance, 1e-12, 1e-12);
    EXPECT_TRUE(indefinite.symmetric);
    EXPECT_FALSE(indefinite.positive_semidefinite);
    EXPECT_NEAR(indefinite.minimum_eigenvalue, -0.1, 1e-14);
    covariance(0, 0) = 1.0;
    covariance(0, 1) = 0.1;
    const auto asymmetric = inspect_covariance(covariance, 1e-12, 1e-12);
    EXPECT_FALSE(asymmetric.symmetric);
    EXPECT_FALSE(asymmetric.positive_semidefinite);
    EXPECT_DOUBLE_EQ(covariance(0, 1), 0.1);
}

/** @brief Verify invalid diagnostic inputs fail explicitly. */
TEST(Numerical, InvalidInputs) {
    const Eigen::MatrixXd rectangular = Eigen::MatrixXd::Zero(2, 3);
    EXPECT_THROW(inspect_covariance(rectangular, 0.0, 0.0), std::invalid_argument);
    EXPECT_THROW(numerical_jacobian(NavStateModel{}, NavState{},
                                    InsErrorState::Constant(1e-3)), std::invalid_argument);
}

}
}
