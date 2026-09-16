#ifndef ANGLEMATH_H
#define ANGLEMATH_H
#include <cmath>

namespace angle
{
   inline constexpr double kPi = 3.14159265358979323846;

   inline constexpr double radToDeg(double radians)
   {
      return radians * (180.0 / kPi);
   }

   // Normalize angle to range (-PI, PI]
   inline double normalizeAngle(double a)
   {
      a = std::fmod(a, 2.0 * kPi);
      if (a <= -kPi)     a += 2.0 * kPi;
      else if (a > kPi)  a -= 2.0 * kPi;
      return a;
   }
}
#endif // ANGLEMATH_H