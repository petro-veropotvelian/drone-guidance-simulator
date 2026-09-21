#include "common/AngleMath.h"
#include "core/Guidance.h"
#include "core/StateDecelerating.h"
#include "core/StateMoving.h"
#include "core/StateStopped.h"
#include "dto/DroneCommand.h"
#include "dto/DroneContext.h"
#include "dto/DroneTelemetry.h"


std::unique_ptr<IDroneState> CStateMoving::decide(DroneContext &ctx,
                                                  const DroneTelemetry &telem,
                                                  DroneCommand &outCmd)
{
   if (-1 == ctx.selTargetIndex || !ctx.selTargetDP.ok())
   {
      outCmd = DroneCommand{Drone::MOVING, 0.0f};  // Hold the mode (safety case)
      return nullptr;
   }
   double angleToTarget{0.0};
   if (ctx.selTargetDP.maneuverRequired)
   {
      const float distToWp = (ctx.navWaypoint - telem.pos).magnitude();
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
   if (!getAngleToTarget(telem.pos, ctx.navWaypoint, angleToTarget))
   {
      // arrived at the waypoint
      outCmd = DroneCommand{Drone::STOPPED, 0.0f};
      return std::make_unique<CStateStopped>();
   }
   ctx.targetBearing = smoothBearing(ctx.targetBearing, angleToTarget, Drone::kBearingBlendAlpha);
   double angleDiff = 0.0;
   if (checkTurnIsNeeded(telem.direction, ctx.targetBearing,
                         Drone::kApproachAbortAngle, angleDiff))

   {
      ctx.requiredAngle = static_cast<float>(angleDiff);
      outCmd =  DroneCommand{Drone::DECELERATING, 0.0f};
      return std::make_unique<CStateDecelerating>();
   }
   else
   {
      outCmd = DroneCommand{Drone::MOVING, 0.0f};      // Continue current stay
   }
   return nullptr;
}