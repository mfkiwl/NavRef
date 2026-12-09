#pragma once

#include "navref/core/nav_state.hpp"

#include <Eigen/Core>
#include <functional>

namespace navref {

struct CovarianceDiagnostics {
    bool symmetric;
    bool positive_semidefinite;
    double maximum_asymmetry;
    double minimum_eigenvalue;
    double symmetry_tolerance;
    double eigenvalue_tolerance;
};

[[nodiscard]] CovarianceDiagnostics inspect_covariance(
    const Eigen::Ref<const Eigen::MatrixXd>& covariance, double absolute_tolerance,
    double relative_tolerance);

using NavStateModel = std::function<Eigen::VectorXd(const NavState&)>;

[[nodiscard]] Eigen::MatrixXd numerical_jacobian(const NavStateModel& model,
                                                const NavState& state,
                                                const InsErrorState& step);

}
