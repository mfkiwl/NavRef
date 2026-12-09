#include "navref/core/nav_state.hpp"
#include "navref/math/so3.hpp"

#include <stdexcept>

namespace navref {
namespace {

/**
 * @brief Check the additive components of a nominal navigation state.
 * @param state Nominal IMU-origin state in the documented frames and units.
 * @throws std::invalid_argument If any additive component is non-finite.
 */
void validate_additive_state(const NavState& state) {
    if (!state.position_ecef_m.allFinite() || !state.velocity_ecef_mps.allFinite() ||
        !state.gyroscope_bias_radps.allFinite() || !state.accelerometer_bias_mps2.allFinite()) {
        throw std::invalid_argument("Navigation state must be finite");
    }
}

/**
 * @brief Check the tangent vector before manifold operations.
 * @param delta INS error vector in position, velocity, attitude, gyro and accelerometer bias order.
 * @throws std::invalid_argument If any component is non-finite.
 */
void validate_error(const InsErrorState& delta) {
    if (!delta.allFinite()) {
        throw std::invalid_argument("INS error state must be finite");
    }
}

}

/**
 * @brief Inject a 15-dimensional INS tangent increment into a nominal state.
 * @param state Nominal reference state; attitude is body-to-ECEF.
 * @param delta Additive position, velocity and biases with right-local attitude increment.
 * @return Updated nominal state, with a unit attitude quaternion.
 * @throws std::invalid_argument If the state, correction or resulting additive state is invalid.
 * @see docs/mathematical-reference.md, Section 2.
 */
NavState boxplus(const NavState& state, const InsErrorState& delta) {
    validate_additive_state(state);
    validate_error(delta);
    NavState result = state;
    result.position_ecef_m += delta.segment<3>(0);
    result.velocity_ecef_mps += delta.segment<3>(3);
    result.attitude_body_to_ecef = so3::boxplus(state.attitude_body_to_ecef, delta.segment<3>(6));
    result.gyroscope_bias_radps += delta.segment<3>(9);
    result.accelerometer_bias_mps2 += delta.segment<3>(12);
    validate_additive_state(result);
    return result;
}

/**
 * @brief Compute the local tangent difference of two nominal INS states.
 * @param target Target state.
 * @param reference Reference state defining the attitude tangent space.
 * @return INS error vector; attitude uses the principal right-local logarithm.
 * @throws std::invalid_argument If either state or the resulting error is invalid.
 * @see docs/mathematical-reference.md, Section 2.
 */
InsErrorState boxminus(const NavState& target, const NavState& reference) {
    validate_additive_state(target);
    validate_additive_state(reference);
    InsErrorState delta;
    delta.segment<3>(0) = target.position_ecef_m - reference.position_ecef_m;
    delta.segment<3>(3) = target.velocity_ecef_mps - reference.velocity_ecef_mps;
    delta.segment<3>(6) = so3::boxminus(target.attitude_body_to_ecef,
                                     reference.attitude_body_to_ecef);
    delta.segment<3>(9) = target.gyroscope_bias_radps - reference.gyroscope_bias_radps;
    delta.segment<3>(12) = target.accelerometer_bias_mps2 - reference.accelerometer_bias_mps2;
    validate_error(delta);
    return delta;
}

/**
 * @brief Build the tangent-coordinate reset Jacobian after nominal state injection.
 * @param injected_error Correction expressed in the previous nominal state's tangent space.
 * @return Identity on additive blocks and the SO(3) right Jacobian on the attitude block.
 * @throws std::invalid_argument If the correction is invalid.
 * @see docs/mathematical-reference.md, Section 5.
 */
InsErrorCovariance error_reset_jacobian(const InsErrorState& injected_error) {
    validate_error(injected_error);
    InsErrorCovariance G = InsErrorCovariance::Identity();
    G.block<3, 3>(6, 6) = so3::right_jacobian(injected_error.segment<3>(6));
    return G;
}

}
