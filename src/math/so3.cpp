#include "navref/math/so3.hpp"

#include <cmath>
#include <stdexcept>

namespace navref::so3 {
namespace {

/**
 * @brief Validate and normalize a quaternion with only small unit-norm drift.
 * @param rotation Hamilton quaternion representing a rotation.
 * @return Unit quaternion with the original sign.
 * @throws std::invalid_argument If the quaternion is non-finite or not near unit norm.
 */
Eigen::Quaterniond checked_unit_quaternion(const Eigen::Quaterniond& rotation) {
    const double norm = rotation.coeffs().stableNorm();
    if (!std::isfinite(norm) || std::abs(norm - 1.0) > 1e-10) {
        throw std::invalid_argument("SO(3) requires a finite unit quaternion");
    }
    Eigen::Quaterniond normalized = rotation;
    normalized.coeffs() /= norm;
    return normalized;
}

/**
 * @brief Calculate the finite magnitude of a rotation vector.
 * @param vector Rotation vector in radians.
 * @return Rotation angle magnitude in radians.
 * @throws std::invalid_argument If the vector or its magnitude is non-finite.
 */
double rotation_angle(const Eigen::Vector3d& vector) {
    const double angle = vector.stableNorm();
    if (!vector.allFinite() || !std::isfinite(angle)) {
        throw std::invalid_argument("Rotation vector must be finite");
    }
    return angle;
}

}

/**
 * @brief Construct the skew-symmetric cross-product matrix.
 * @param vector Three-vector.
 * @return Matrix A satisfying A times b = vector cross b.
 * @throws std::invalid_argument If the input is non-finite.
 */
Eigen::Matrix3d skew(const Eigen::Vector3d& vector) {
    if (!vector.allFinite()) {
        throw std::invalid_argument("Skew vector must be finite");
    }
    Eigen::Matrix3d matrix;
    matrix << 0.0, -vector.z(), vector.y(),
              vector.z(), 0.0, -vector.x(),
              -vector.y(), vector.x(), 0.0;
    return matrix;
}

/**
 * @brief Evaluate the SO(3) exponential map as a Hamilton unit quaternion.
 * @param rotation_vector_rad Rotation vector in radians.
 * @return Unit quaternion representing the rotation.
 * @throws std::invalid_argument If the rotation vector is non-finite.
 * @see docs/mathematical-reference.md, Section 2.
 */
Eigen::Quaterniond exp(const Eigen::Vector3d& rotation_vector_rad) {
    const double angle = rotation_angle(rotation_vector_rad);
    Eigen::Quaterniond result;
    if (angle < 1e-4) {
        const double square = angle * angle;
        const double scale = 0.5 - square / 48.0 + square * square / 3840.0;
        result.w() = 1.0 - square / 8.0 + square * square / 384.0;
        result.vec() = scale * rotation_vector_rad;
    } else {
        result.w() = std::cos(0.5 * angle);
        result.vec() = std::sin(0.5 * angle) * (rotation_vector_rad / angle);
    }
    return result.normalized();
}

/**
 * @brief Evaluate the principal SO(3) logarithm, invariant to quaternion sign.
 * @param rotation Hamilton unit quaternion (small normalization drift accepted).
 * @return Principal rotation vector in radians, with norm at most pi.
 * @throws std::invalid_argument If the quaternion is not a finite near-unit quaternion.
 * @note At exactly pi the axis sign is not unique; a lexicographic sign convention is used.
 * @see docs/mathematical-reference.md, Section 2.
 */
Eigen::Vector3d log(const Eigen::Quaterniond& rotation) {
    Eigen::Quaterniond q = checked_unit_quaternion(rotation);
    if (q.w() < 0.0 ||
        (q.w() == 0.0 &&
         (q.x() < 0.0 || (q.x() == 0.0 &&
          (q.y() < 0.0 || (q.y() == 0.0 && q.z() < 0.0)))))) {
        q.coeffs() *= -1.0;
    }
    const double sine_half_angle = q.vec().stableNorm();
    if (sine_half_angle < 1e-12) {
        return 2.0 * q.vec();
    }
    const double angle = 2.0 * std::atan2(sine_half_angle, q.w());
    return (angle / sine_half_angle) * q.vec();
}

/**
 * @brief Evaluate the SO(3) right Jacobian in rotation-vector coordinates.
 * @param rotation_vector_rad Rotation vector in radians.
 * @return Jacobian satisfying Exp(phi + d) approximately Exp(phi) Exp(Jr(phi) d).
 * @throws std::invalid_argument If the rotation vector is non-finite.
 * @see docs/mathematical-reference.md, Section 2.
 */
Eigen::Matrix3d right_jacobian(const Eigen::Vector3d& rotation_vector_rad) {
    const double angle = rotation_angle(rotation_vector_rad);
    if (angle < 1e-4) {
        const double square = angle * angle;
        const Eigen::Matrix3d A = skew(rotation_vector_rad);
        return Eigen::Matrix3d::Identity() -
               (0.5 - square / 24.0 + square * square / 720.0) * A +
               (1.0 / 6.0 - square / 120.0 + square * square / 5040.0) * A * A;
    }
    const Eigen::Matrix3d axis = skew(rotation_vector_rad / angle);
    const double sine_half = std::sin(0.5 * angle);
    return Eigen::Matrix3d::Identity() - (2.0 * sine_half * sine_half / angle) * axis +
           (1.0 - std::sin(angle) / angle) * axis * axis;
}

/**
 * @brief Inject a right-multiplicative local attitude increment.
 * @param rotation Reference Hamilton unit quaternion.
 * @param delta_rad Local-frame rotation-vector increment in radians.
 * @return Updated unit quaternion rotation times Exp(delta).
 * @throws std::invalid_argument If the input rotation or increment is invalid.
 */
Eigen::Quaterniond boxplus(const Eigen::Quaterniond& rotation,
                          const Eigen::Vector3d& delta_rad) {
    return (checked_unit_quaternion(rotation) * exp(delta_rad)).normalized();
}

/**
 * @brief Compute the right-local attitude difference between two rotations.
 * @param target Target unit quaternion.
 * @param reference Reference unit quaternion defining the local tangent space.
 * @return Principal vector Log(reference inverse times target) in radians.
 * @throws std::invalid_argument If either quaternion is invalid.
 */
Eigen::Vector3d boxminus(const Eigen::Quaterniond& target, const Eigen::Quaterniond& reference) {
    return log(checked_unit_quaternion(reference).conjugate() * checked_unit_quaternion(target));
}

}
