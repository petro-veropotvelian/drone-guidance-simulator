#define _USE_MATH_DEFINES
#include "common/Debug.h"
#include "core/AnalyticalSolver.h"
#include <cmath>

namespace 
{
   constexpr double G = 9.81;            // gravitational acceleration m/s^2
}

DropPointResult CAnalyticalSolver::solve(const Coord &dronePos, const Coord &targetPos,
                                         float altitude, float accelPath, float attackSpeed,
                                         const AmmoParams &ammo)
{
   DropPointResult result;
   if (attackSpeed <= 0.0)
   {
      showError("Attack speed must be positive.");
      result.status = DropPointStatus::ERR_INVALID_INPUT;
      return result;
   }
   if (altitude <= 0.0f)
   {
      showError("Drone altitude must be positive.");
      result.status = DropPointStatus::ERR_INVALID_INPUT;
      return result;
   }
   if (ammo.mass <= 0.0)
   {
      showError("Ammunition mass must be positive.");
      result.status = DropPointStatus::ERR_INVALID_INPUT;
      return result;
   }
   if (ammo.drag <= 0.0)
   {
      showError("Ammunition drag coefficient must be positive.");
      result.status = DropPointStatus::ERR_INVALID_INPUT;
      return result;
   }

   const double v  = static_cast<double>(attackSpeed);
   const double m  = static_cast<double>(ammo.mass);
   const double d  = static_cast<double>(ammo.drag);
   const double l  = static_cast<double>(ammo.lift);
   const double zd = static_cast<double>(altitude);

   // Calculate cubic equation coefficients
   // a*t^3 + b*t^2 + c = 0  (derived from ballistic model)
   const double aCoeff = (d * m * G) - 2.0 * (v * d * d * l);
   if (aCoeff == 0.0)
   {
      showError("Coefficient 'a' is zero: equation is degenerate for these inputs.");
      result.status = DropPointStatus::ERR_ZERO_A_COEFF;
      return result;
   }

   const double bCoeff = -3.0 * G * m * m +
                           3.0 * v * m * l * d;
   const double cCoeff = 6.0 * zd * m * m;

    // Depressed cubic coefficients (p, q)
    const double aCoeff2 = aCoeff * aCoeff;
    const double aCoeff3 = aCoeff2 * aCoeff;

    const double pCoeff = -(bCoeff * bCoeff) / (3.0 * aCoeff2);
   if (pCoeff >= 0.0)
   {
      showError("Coefficient 'p' is non-negative (" + std::to_string(pCoeff) +
                  "): no real-valued solution exists for these inputs.");
      result.status = DropPointStatus::ERR_NONNEGATIVE_P_COEFF;
      return result;
   }

   const double qCoeff = (2.0 * bCoeff * bCoeff * bCoeff) / (27.0 * aCoeff3) +
                         (cCoeff / aCoeff);

   // Phase angle via arccos (trigonometric method for 3 real roots) 
   const double acosArg = ((3.0 * qCoeff) / (2.0 * pCoeff)) *
                           std::sqrt(-3.0 / pCoeff);

   if (acosArg < -1.0 || acosArg > 1.0)
   {
      showError("acos argument " + std::to_string(acosArg) +
               " is outside [-1, 1]: inputs produce no real flight time.");
      result.status = DropPointStatus::ERR_ACOS_OUT_OF_DOMAIN;
      return result;
   }

   const double phiAngle = std::acos(acosArg);

   // Flight time
   const double flightTime = 2.0 * std::sqrt(-pCoeff / 3.0) *
                             std::cos((phiAngle + 4.0 * M_PI) / 3.0) -
                             (bCoeff / (3.0 * aCoeff));
   if (flightTime <= 0.0)
   {
      showError("Flight time is non-positive (" + std::to_string(flightTime) +
                " s): check drone height and ammunition parameters.");
      result.status = DropPointStatus::ERR_NONPOSITIVE_FLIGHT_TIME;
      return result;
   }

   // Horizontal release distance (power series)
   const double t  = flightTime;
   const double t2 = t * t;
   const double t3 = t2 * t;
   const double t4 = t3 * t;
   const double t5 = t4 * t;

   const double l2 = l * l;
   const double l4 = l2 * l2;
   const double d2 = d * d;
   const double d3 = d2 * d;
   const double d4 = d3 * d;
   const double m2 = m * m;
   const double m3 = m2 * m;
   const double m4 = m3 * m;

   const double term1 = v * t;

   const double term2 = (d * t2 * v) / (2.0 * m);

   const double term3 = (t3 * (6.0 * G * d * l * m -
                               6.0 * d2 * v * (l2 - 1.0))) /
                        (36.0 * m2);
   const double l2p1  = l2 + 1.0;   // (l^2 + 1) - appears repeatedly
   const double l2p1s = l2p1 * l2p1;

   const double term4 = (t4 * (3.0 * d3 * l2 * v * l2p1 +
                                 6.0 * d3 * l2p1 * l4 * v -
                                 6.0 * G * d2 * l * m * (l4 + l2 + 1.0))) /
                        (36.0 * l2p1s * m3);

   const double term5 = (t5 * (3.0 * d3 * G * l2 * l * m -
                                 3.0 * d4 * l2 * v * l2p1)) /
                        (36.0 * l2p1 * m4);

   const double horizDist = term1 - term2 + term3 + term4 + term5;

   if (horizDist <= 0.0)
   {
      showError("Horizontal release distance is non-positive (" +
                 std::to_string(horizDist) + " m).");
      result.status = DropPointStatus::ERR_NONPOSITIVE_HORIZ_DIST;
      return result;
   }
   result.horizDist = horizDist;
   result.ammoFlightTime = flightTime;
   // Distance from drone to target
   float distanceToTarget =  dronePos.distance(targetPos);

   result.maneuverRequired = (result.horizDist > distanceToTarget);
   if (result.maneuverRequired) // additional maneuver is required
   {
      // Degenerative case: The drone's initial coordinates coincide
      // with the target's coordinates.
      if (fabs(distanceToTarget) < 1e-6)
      {
         std::cout << "Attention! The drone is directly above the target.\n";
         result.intermediatePoint.x = targetPos.x - (result.horizDist + accelPath);
         result.intermediatePoint.y = targetPos.y;
         distanceToTarget = result.horizDist + accelPath;
      }
      else
      {
         // Place intermediate point on the line drone -> target, at
         // distance (horizDist + accelPath) from target measured
         // toward the drone.
         const float k = (result.horizDist + accelPath) / distanceToTarget;
         result.intermediatePoint = targetPos - (targetPos - dronePos) * k;
         distanceToTarget = result.intermediatePoint.distance(targetPos);
      }
      result.ratio =  (distanceToTarget - result.horizDist)/distanceToTarget;
      result.dropPoint = result.intermediatePoint + (targetPos - result.intermediatePoint) * result.ratio;
   }
   else
   {
      result.ratio = (distanceToTarget - result.horizDist)/distanceToTarget;
      result.dropPoint = dronePos + (targetPos - dronePos) * result.ratio;
   }
   result.status = DropPointStatus::OK;
   return result;
}