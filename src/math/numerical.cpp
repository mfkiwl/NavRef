#include "navref/math/numerical.hpp"

#include <Eigen/Eigenvalues>
#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace navref {

/**
 * @brief Inspect covariance symmetry and positive semidefiniteness without changing it.
 * @param covariance Nonempty square finite matrix in its declared tangent coordinates.
 * @param absolute_tolerance Nonnegative absolute tolerance in the supplied scaling.
 * @param relative_tolerance Nonnegative dimensionless relative tolerance.
 * @return Symmetry and PSD flags, observed asymmetry, minimum eigenvalue and tolerances.
 * @throws std::invalid_argument If the input matrix or tolerances are invalid.
 * @throws std::runtime_error If the symmetric eigensolver fails.
 * @throws std::overflow_error If diagnostic arithmetic is non-finite.
 * @note Scale heterogeneous physical units explicitly before interpreting these diagnostics.
 */
CovarianceDiagnostics inspect_covariance(const Eigen::Ref<const Eigen::MatrixXd>& covariance,
                                         double absolute_tolerance,
                                         double relative_tolerance) {
    if (covariance.rows() == 0 || covariance.rows() != covariance.cols() ||
        !covariance.allFinite() || !std::isfinite(absolute_tolerance) ||
        !std::isfinite(relative_tolerance) || absolute_tolerance < 0.0 ||
        relative_tolerance < 0.0) {
        throw std::invalid_argument("Invalid covariance or tolerance");
    }
    const double scale = covariance.cwiseAbs().maxCoeff();
    const double symmetry_tolerance = absolute_tolerance + relative_tolerance * scale;
    const double asymmetry = (covariance - covariance.transpose()).cwiseAbs().maxCoeff();
    const Eigen::MatrixXd symmetric_part = 0.5 * covariance + 0.5 * covariance.transpose();
    const Eigen::SelfAdjointEigenSolver<Eigen::MatrixXd> solver(symmetric_part,
                                                              Eigen::EigenvaluesOnly);
    if (solver.info() != Eigen::Success || !solver.eigenvalues().allFinite()) {
        throw std::runtime_error("Covariance eigensolver failed");
    }
    const double minimum = solver.eigenvalues().minCoeff();
    const double eigenvalue_tolerance =
        absolute_tolerance + relative_tolerance * solver.eigenvalues().cwiseAbs().maxCoeff();
    if (!std::isfinite(asymmetry) || !std::isfinite(symmetry_tolerance) ||
        !std::isfinite(eigenvalue_tolerance)) {
        throw std::overflow_error("Covariance diagnostic overflow");
    }
    const bool symmetric = asymmetry <= symmetry_tolerance;
    return {symmetric, symmetric && minimum >= -eigenvalue_tolerance, asymmetry, minimum,
            symmetry_tolerance, eigenvalue_tolerance};
}

/**
 * @brief Approximate a vector model's Jacobian using central differences in INS tangent space.
 * @param model Deterministic function of a nominal navigation state with fixed output dimension.
 * @param state Nominal linearization state.
 * @param step Positive finite step for each tangent coordinate in its native units.
 * @return Model-output Jacobian with 15 columns in the canonical error-state order.
 * @throws std::invalid_argument If the model, step or model output is invalid or inconsistent.
 * @throws std::overflow_error If a finite difference cannot be represented.
 * @see docs/mathematical-reference.md, Section 2.
 */
Eigen::MatrixXd numerical_jacobian(const NavStateModel& model, const NavState& state,
                                   const InsErrorState& step) {
    if (!model || !step.allFinite() || (step.array() <= 0.0).any()) {
        throw std::invalid_argument("Numerical Jacobian requires positive finite steps");
    }
    const Eigen::VectorXd nominal = model(state);
    if (nominal.size() == 0 || !nominal.allFinite()) {
        throw std::invalid_argument("Invalid nominal model output");
    }
    Eigen::MatrixXd H(nominal.size(), kInsErrorStateDimension);
    for (int column = 0; column < kInsErrorStateDimension; ++column) {
        InsErrorState delta = InsErrorState::Zero();
        delta(column) = step(column);
        const Eigen::VectorXd plus = model(boxplus(state, delta));
        const Eigen::VectorXd minus = model(boxplus(state, -delta));
        if (plus.size() != nominal.size() || minus.size() != nominal.size() ||
            !plus.allFinite() || !minus.allFinite()) {
            throw std::invalid_argument("Invalid perturbed model output");
        }
        H.col(column) = (0.5 * plus - 0.5 * minus) / step(column);
    }
    if (!H.allFinite()) {
        throw std::overflow_error("Non-finite numerical Jacobian");
    }
    return H;
}

}
