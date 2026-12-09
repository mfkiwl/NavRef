#pragma once

#include <Eigen/Core>
#include <Eigen/Geometry>

namespace navref {

inline constexpr int kInsErrorStateDimension = 15;
using InsErrorState = Eigen::Matrix<double, kInsErrorStateDimension, 1>;
using InsErrorCovariance = Eigen::Matrix<double, kInsErrorStateDimension, kInsErrorStateDimension>;

/** Nominal IMU-origin state; default construction is not a valid navigation solution. */
struct NavState {
    Eigen::Vector3d position_ecef_m = Eigen::Vector3d::Zero();
    Eigen::Vector3d velocity_ecef_mps = Eigen::Vector3d::Zero();
    Eigen::Quaterniond attitude_body_to_ecef = Eigen::Quaterniond::Identity();
    Eigen::Vector3d gyroscope_bias_radps = Eigen::Vector3d::Zero();
    Eigen::Vector3d accelerometer_bias_mps2 = Eigen::Vector3d::Zero();
};

[[nodiscard]] NavState boxplus(const NavState& state, const InsErrorState& delta);
[[nodiscard]] InsErrorState boxminus(const NavState& target, const NavState& reference);
[[nodiscard]] InsErrorCovariance error_reset_jacobian(const InsErrorState& injected_error);

}
