#pragma once

#include <Eigen/Core>
#include <Eigen/Geometry>

namespace navref::so3 {

[[nodiscard]] Eigen::Matrix3d skew(const Eigen::Vector3d& vector);
[[nodiscard]] Eigen::Quaterniond exp(const Eigen::Vector3d& rotation_vector_rad);
[[nodiscard]] Eigen::Vector3d log(const Eigen::Quaterniond& rotation);
[[nodiscard]] Eigen::Matrix3d right_jacobian(const Eigen::Vector3d& rotation_vector_rad);
[[nodiscard]] Eigen::Quaterniond boxplus(const Eigen::Quaterniond& rotation,
                                        const Eigen::Vector3d& delta_rad);
[[nodiscard]] Eigen::Vector3d boxminus(const Eigen::Quaterniond& target,
                                      const Eigen::Quaterniond& reference);

}
