#include "navref/math/atlas.hpp"
#include "navref/math/physical_constants.hpp"

#include <cmath>
#include <stdexcept>

namespace navref::atlas {
namespace {

/**
 * @brief Check the finite and canonical coordinates of a geodetic position.
 * @param position Latitude and longitude in radians, ellipsoidal height in meters.
 * @throws std::invalid_argument If a coordinate is non-finite or an angle is out of range.
 */
void validate_geodetic(const GeodeticPosition& position) {
    if (!std::isfinite(position.latitude_rad) || !std::isfinite(position.longitude_rad) ||
        !std::isfinite(position.ellipsoidal_height_m) ||
        std::abs(position.latitude_rad) > kPi / 2.0 ||
        std::abs(position.longitude_rad) > kPi) {
        throw std::invalid_argument("Invalid WGS84 geodetic coordinates");
    }
}

/**
 * @brief Calculate the WGS84 prime vertical radius of curvature.
 * @param latitude_rad Geodetic latitude in radians.
 * @return Prime vertical radius in meters.
 */
double prime_vertical_radius_m(double latitude_rad) {
    const double sin_latitude = std::sin(latitude_rad);
    return kWgs84SemiMajorAxisM /
           std::sqrt(1.0 - kWgs84EccentricitySquared * sin_latitude * sin_latitude);
}

/**
 * @brief Validate a Cartesian position or displacement.
 * @param position Cartesian vector in meters.
 * @throws std::invalid_argument If any component is non-finite.
 */
void validate_cartesian(const Eigen::Vector3d& position) {
    if (!position.allFinite()) {
        throw std::invalid_argument("Cartesian coordinates must be finite");
    }
}

}

/**
 * @brief Convert WGS84 geodetic coordinates to Earth-fixed Cartesian position.
 * @param position Latitude/longitude in radians and ellipsoidal height in meters.
 * @return ECEF position in meters.
 * @throws std::invalid_argument If the input is non-finite or outside angular bounds.
 * @throws std::overflow_error If the resulting position is non-finite.
 * @see docs/mathematical-reference.md, Section 1, Atlas coordinate transformations.
 */
Eigen::Vector3d geodetic_to_ecef(const GeodeticPosition& position) {
    validate_geodetic(position);
    const double latitude = position.latitude_rad;
    const double longitude = position.longitude_rad;
    const double height = position.ellipsoidal_height_m;
    const double radius = prime_vertical_radius_m(latitude);
    const double horizontal_radius =
        std::abs(latitude) == kPi / 2.0 ? 0.0 : (radius + height) * std::cos(latitude);
    const Eigen::Vector3d result(
        horizontal_radius * std::cos(longitude),
        horizontal_radius * std::sin(longitude),
        (radius * (1.0 - kWgs84EccentricitySquared) + height) * std::sin(latitude));
    if (!result.allFinite()) {
        throw std::overflow_error("Geodetic conversion overflow");
    }
    return result;
}

/**
 * @brief Convert an ECEF position to WGS84 geodetic latitude, longitude and height.
 * @param position_ecef_m Earth-fixed Cartesian position in meters.
 * @return Geodetic coordinates in radians and meters; longitude zero on the exact polar axis.
 * @throws std::invalid_argument If input is non-finite or lies in the unsupported deep interior.
 * @throws std::runtime_error If the iteration fails to converge.
 * @note Intended for navigation near and outside Earth, not arbitrary interior geodesy.
 * @see docs/mathematical-reference.md, Section 1, Atlas coordinate transformations.
 */
GeodeticPosition ecef_to_geodetic(const Eigen::Vector3d& position_ecef_m) {
    validate_cartesian(position_ecef_m);
    const double x = position_ecef_m.x();
    const double y = position_ecef_m.y();
    const double z = position_ecef_m.z();
    const double p = std::hypot(x, y);
    const double radius = std::hypot(p, z);
    if (!std::isfinite(radius) || radius < kWgs84SemiMajorAxisM / 2.0) {
        throw std::invalid_argument("ECEF radius outside supported navigation domain");
    }
    if (p == 0.0) {
        return {std::copysign(kPi / 2.0, z), 0.0, std::abs(z) - kWgs84SemiMinorAxisM};
    }

    const double longitude = std::atan2(y, x);
    double latitude = std::atan2(z, p * (1.0 - kWgs84EccentricitySquared));
    constexpr int kMaxIterations = 30;
    constexpr double kLatitudeToleranceRad = 1e-14;
    for (int iteration = 0; iteration < kMaxIterations; ++iteration) {
        const double next = std::atan2(
            z + kWgs84EccentricitySquared * prime_vertical_radius_m(latitude) * std::sin(latitude),
            p);
        if (std::abs(next - latitude) <= kLatitudeToleranceRad) {
            latitude = next;
            const double sin_latitude = std::sin(latitude);
            const double height = p * std::cos(latitude) + z * sin_latitude -
                kWgs84SemiMajorAxisM *
                std::sqrt(1.0 - kWgs84EccentricitySquared * sin_latitude * sin_latitude);
            return {latitude, longitude, height};
        }
        latitude = next;
    }
    throw std::runtime_error("ECEF to geodetic iteration did not converge");
}

/**
 * @brief Build a rotation from ECEF vectors to local east, north and up axes.
 * @param origin Explicit WGS84 local frame origin.
 * @return Right-handed ECEF-to-ENU rotation matrix.
 * @throws std::invalid_argument If the origin is invalid.
 */
Eigen::Matrix3d rotation_ecef_to_enu(const GeodeticPosition& origin) {
    validate_geodetic(origin);
    const double slat = std::sin(origin.latitude_rad);
    const double clat = std::cos(origin.latitude_rad);
    const double slon = std::sin(origin.longitude_rad);
    const double clon = std::cos(origin.longitude_rad);
    Eigen::Matrix3d rotation;
    rotation << -slon, clon, 0.0,
                -slat * clon, -slat * slon, clat,
                clat * clon, clat * slon, slat;
    return rotation;
}

/**
 * @brief Build a rotation from ECEF vectors to local north, east and down axes.
 * @param origin Explicit WGS84 local frame origin.
 * @return Right-handed ECEF-to-NED rotation matrix.
 * @throws std::invalid_argument If the origin is invalid.
 */
Eigen::Matrix3d rotation_ecef_to_ned(const GeodeticPosition& origin) {
    const Eigen::Matrix3d enu = rotation_ecef_to_enu(origin);
    Eigen::Matrix3d ned;
    ned.row(0) = enu.row(1);
    ned.row(1) = enu.row(0);
    ned.row(2) = -enu.row(2);
    return ned;
}

/**
 * @brief Construct a fixed local tangent frame at a geodetic origin.
 * @param origin WGS84 origin; longitude defines the local axes even at a pole.
 * @throws std::invalid_argument If the origin is invalid.
 * @throws std::overflow_error If the ECEF origin cannot be represented.
 */
LocalFrame::LocalFrame(const GeodeticPosition& origin)
    : origin_ecef_m_(geodetic_to_ecef(origin)),
      rotation_ecef_to_enu_(rotation_ecef_to_enu(origin)),
      rotation_ecef_to_ned_(rotation_ecef_to_ned(origin)) {}

/**
 * @brief Transform an absolute ECEF position into local ENU coordinates.
 * @param position_ecef_m Absolute ECEF position in meters.
 * @return Local ENU displacement from the origin in meters.
 * @throws std::invalid_argument If input is non-finite.
 */
Eigen::Vector3d LocalFrame::ecef_to_enu(const Eigen::Vector3d& position_ecef_m) const {
    validate_cartesian(position_ecef_m);
    return rotation_ecef_to_enu_ * (position_ecef_m - origin_ecef_m_);
}

/**
 * @brief Transform local ENU coordinates into an absolute ECEF position.
 * @param position_enu_m Local ENU displacement in meters.
 * @return Absolute ECEF position in meters.
 * @throws std::invalid_argument If input is non-finite.
 */
Eigen::Vector3d LocalFrame::enu_to_ecef(const Eigen::Vector3d& position_enu_m) const {
    validate_cartesian(position_enu_m);
    return origin_ecef_m_ + rotation_ecef_to_enu_.transpose() * position_enu_m;
}

/**
 * @brief Transform an absolute ECEF position into local NED coordinates.
 * @param position_ecef_m Absolute ECEF position in meters.
 * @return Local NED displacement from the origin in meters.
 * @throws std::invalid_argument If input is non-finite.
 */
Eigen::Vector3d LocalFrame::ecef_to_ned(const Eigen::Vector3d& position_ecef_m) const {
    validate_cartesian(position_ecef_m);
    return rotation_ecef_to_ned_ * (position_ecef_m - origin_ecef_m_);
}

/**
 * @brief Transform local NED coordinates into an absolute ECEF position.
 * @param position_ned_m Local NED displacement in meters.
 * @return Absolute ECEF position in meters.
 * @throws std::invalid_argument If input is non-finite.
 */
Eigen::Vector3d LocalFrame::ned_to_ecef(const Eigen::Vector3d& position_ned_m) const {
    validate_cartesian(position_ned_m);
    return origin_ecef_m_ + rotation_ecef_to_ned_.transpose() * position_ned_m;
}

}
