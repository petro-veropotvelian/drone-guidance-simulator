#include "common/Debug.h"
#include "core/DropGeometry.h"
DropPointResult buildDropPoint(double horizDist,
                               double flightTime,
                               const Coord &dronePos,
                               const Coord &targetPos,
                               float accelPath)
{
   DropPointResult result;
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

         DEBUG("Attention! The drone is directly above the target.\n");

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