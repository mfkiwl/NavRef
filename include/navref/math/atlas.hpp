#pragma once

#include <Eigen/Core>

namespace navref::atlas {

struct GeodeticPosition {
    double latitude_rad;
    double longitude_rad;
    double ellipsoidal_height_m;
};

[[nodiscard]] Eigen::Vector3d geodetic_to_ecef(const GeodeticPosition& position);
[[nodiscard]] GeodeticPosition ecef_to_geodetic(const Eigen::Vector3d& position_ecef_m);
[[nodiscard]] Eigen::Matrix3d rotation_ecef_to_enu(const GeodeticPosition& origin);
[[nodiscard]] Eigen::Matrix3d rotation_ecef_to_ned(const GeodeticPosition& origin);

class LocalFrame {
public:
    explicit LocalFrame(const GeodeticPosition& origin);

    [[nodiscard]] Eigen::Vector3d ecef_to_enu(const Eigen::Vector3d& position_ecef_m) const;
    [[nodiscard]] Eigen::Vector3d enu_to_ecef(const Eigen::Vector3d& position_enu_m) const;
    [[nodiscard]] Eigen::Vector3d ecef_to_ned(const Eigen::Vector3d& position_ecef_m) const;
    [[nodiscard]] Eigen::Vector3d ned_to_ecef(const Eigen::Vector3d& position_ned_m) const;

private:
    Eigen::Vector3d origin_ecef_m_;
    Eigen::Matrix3d rotation_ecef_to_enu_;
    Eigen::Matrix3d rotation_ecef_to_ned_;
};

}
