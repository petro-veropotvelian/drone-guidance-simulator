#include "common/AngleMath.h"
#include "dto/Coord.h"
#include "mavlink/GeoRef.h"
#include <cmath>
#include <cstdint>

namespace
{

constexpr double LDL = 111320.0; // Length of one degree of latitude

double normalize_0_360(double angle)
{
   double result = std::fmod(angle, 360.0);
   if (result < 0.0)
   {
      result += 360.0;
   }
   return result;
}

} // anonymous namespace

GeoPos GeoRef::toGlobal(const Coord &local) const
{
   double X = static_cast<double>(local.x);
   double Y = static_cast<double>(local.y);
   double lat = (lat0Deg + Y / LDL);
   double lon = lon0Deg + X / (LDL * std::cos(lat0Deg * angle::kPi / 180.0));
   GeoPos global;
   global.latE7 = static_cast<int32_t>(std::llround(lat * 1e7));
   global.lonE7 = static_cast<int32_t>(std::llround(lon * 1e7));
   return global;
}


uint16_t headingToCompassCdeg(float dirRad)
{
   double dir_angle = angle::radToDeg(static_cast<double>(dirRad));
   double compass_deg = normalize_0_360(90.0 - dir_angle);
   return static_cast<uint16_t>(std::lround(compass_deg * 100.0f)) % 36000;
}

float headingToYawRad(float dirRad)
{
   double dir_angle = angle::radToDeg(static_cast<double>(dirRad));
   double compass_deg = normalize_0_360(90.0 - dir_angle);
   double compass_rad = (compass_deg *angle::kPi)/180.0;
   return static_cast<float>(angle::normalizeAngle(compass_rad));
}