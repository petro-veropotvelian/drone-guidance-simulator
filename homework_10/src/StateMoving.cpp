#include "core/Guidance.h"
#include "core/StateDecelerating.h"
#include "core/StateMoving.h"
#include "core/StateStopped.h"
#include "dto/DroneCommand.h"
#include "dto/DroneContext.h"
#include "dto/DroneTelemetry.h"
#include <memory>


std::unique_ptr<IDroneState> CStateMoving::decide(DroneContext &ctx,
                                                   const DroneTelemetry &telem,
                                                   DroneCommand &outCmd)
{
   if (-1 == ctx.selTargetIndex || !ctx.selTargetDP.ok())
   {
      outCmd = DroneCommand{Drone::MOVING, 0.0f};  // Hold the mode (safety case)
      return nullptr;
   }
   Coord targetWaypoint = ctx.selTargetDP.maneuverRequired
                                          ? ctx.selTargetDP.intermediatePoint
                                          : ctx.selTargetDP.dropPoint;
   double angleToTarget{0.0};
   if (ctx.selTargetDP.maneuverRequired)
   {
      const float distToWp = (targetWaypoint - telem.pos).magnitude();
      if (distToWp <= ctx.config.accelPath)        // stopping distance remains
      {
         double bearingToDrop   = 0.0;
         double angleDiffToDrop = 0.0;
         if (getAngleToTarget(ctx.selTargetDP.intermediatePoint,
                              ctx.selTargetDP.dropPoint, bearingToDrop))
         {
            checkTurnIsNeeded(telem.direction, bearingToDrop,
                              ctx.config.turnThreshold, angleDiffToDrop);
         }
         ctx.requiredAngle = static_cast<float>(angleDiffToDrop);
         outCmd = DroneCommand{Drone::DECELERATING, 0.0f};
         return std::make_unique<CStateDecelerating>();
      }
   }
   if (!getAngleToTarget(telem.pos, targetWaypoint, angleToTarget))
   {
      // arrived at the waypoint
      outCmd = DroneCommand{Drone::STOPPED, 0.0f};
      return std::make_unique<CStateStopped>();
   }
   double angleDiff = 0.0;
   // PURSUIT: against maneuvering targets a re-aim costs a full decelerate ->
   // stop -> turn -> accelerate cycle (many seconds), during which the
   // predicted drop point moves anyway. So while the drop point is still
   // AHEAD (|heading error| < 90 deg) we keep flying and let the drop gate
   // catch the miss minimum of this leg. We brake for a re-aim only once the
   // drop point is behind us, i.e. the leg is genuinely spent.
   constexpr double kOverflownAngle = 1.5707963; // 90 deg
   if (checkTurnIsNeeded(telem.direction, angleToTarget,
                          kOverflownAngle, angleDiff))

   {
      // drop point behind us -> brake, then turn onto a fresh leg
      ctx.requiredAngle = static_cast<float>(angleDiff);
      outCmd =  DroneCommand{Drone::DECELERATING, 0.0f};
      return std::make_unique<CStateDecelerating>();
   }
   
   outCmd = DroneCommand{Drone::MOVING, 0.0f};      // Continue current stay
   return nullptr;
}