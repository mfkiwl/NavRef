#pragma once

namespace navref {

inline constexpr double kPi = 3.141592653589793238462643383279502884;
inline constexpr double kWgs84SemiMajorAxisM = 6378137.0;
inline constexpr double kWgs84InverseFlattening = 298.257223563;
inline constexpr double kWgs84Flattening = 1.0 / kWgs84InverseFlattening;
inline constexpr double kWgs84SemiMinorAxisM = kWgs84SemiMajorAxisM * (1.0 - kWgs84Flattening);
inline constexpr double kWgs84EccentricitySquared = kWgs84Flattening * (2.0 - kWgs84Flattening);
inline constexpr double kWgs84EarthRotationRadps = 7.292115e-5;
inline constexpr double kWgs84GravitationalParameterM3ps2 = 3.986004418e14;

}
