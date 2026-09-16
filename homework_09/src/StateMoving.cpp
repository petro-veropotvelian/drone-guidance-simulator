#include "common/AngleMath.h"
#include "core/Guidance.h"
#include "core/StateDecelerating.h"
#include "core/StateMoving.h"
#include "core/StateStopped.h"
#include "dto/DroneContext.h"
//#include <iostream>

std::unique_ptr<IDroneState> CStateMoving::execute(DroneContext &ctx)
{
   if (-1 == ctx.selTargetIndex || !ctx.selTargetDP.ok())
   {
      return nullptr;
   }
   Coord targetWaypoint = ctx.selTargetDP.maneuverRequired
                                          ? ctx.selTargetDP.intermediatePoint
                                          : ctx.selTargetDP.dropPoint;
   double angleToTarget{0.0};
   if (ctx.selTargetDP.maneuverRequired)
   {
      const float distToWp = (targetWaypoint - ctx.currentPos).magnitude();
      if (distToWp <= ctx.config.accelPath)        // stopping distance remains
      {
         // the turn‑in angle required at the intermediate point - toward
         // the dropPoint (leg2)
         double bearingToDrop   = 0.0;
         double angleDiffToDrop = 0.0;
         if (getAngleToTarget(ctx.selTargetDP.intermediatePoint,
                              ctx.selTargetDP.dropPoint, bearingToDrop))
         {
            checkTurnIsNeeded(ctx.currentDir, bearingToDrop,
                                  ctx.config.turnThreshold, angleDiffToDrop);
         }
         ctx.requiredAngle = static_cast<float>(angleDiffToDrop);
         ctx.accumDist = 0.0f;
         // Advance position along current direction
         const float distThisStep = static_cast<float>(ctx.currentSpeed * ctx.config.simTimeStep);
         ctx.currentPos.x += static_cast<float>(std::cos(ctx.currentDir)) * distThisStep;
         ctx.currentPos.y += static_cast<float>(std::sin(ctx.currentDir)) * distThisStep;
         return std::make_unique<CStateDecelerating>();
      }
   }

   if (!getAngleToTarget(ctx.currentPos, targetWaypoint, angleToTarget))
   {
      // drone arrived at the waypoint
      ctx.currentSpeed = 0.0f;
      return std::make_unique<CStateStopped>();
   }
   double angleDiff = 0.0;
   if (!checkTurnIsNeeded(ctx.currentDir, angleToTarget,
                          ctx.config.turnThreshold, angleDiff))
   {
      // direction still valid - adavnce one step with cruise speed
      // Advance position along current direction
      const float distThisStep = static_cast<float>(ctx.currentSpeed * ctx.config.simTimeStep);
      ctx.currentPos.x += static_cast<float>(std::cos(ctx.currentDir)) * distThisStep;
      ctx.currentPos.y += static_cast<float>(std::sin(ctx.currentDir)) * distThisStep;
   }
   else
   {
      // Direction deviation exceeds turnThreshold - must brake before turning
      ctx.currentSpeed = ctx.config.attackSpeed;  // start deceleration from cruise speed
      ctx.accumDist = 0.0f;
      // Store the required turn now so STOPPED can use it directly
      ctx.requiredAngle = static_cast<float>(angleDiff);
      // Direction is not valid, but we still keep moving by inertia.
      const float distThisStep = static_cast<float>(ctx.config.attackSpeed * ctx.config.simTimeStep);
      ctx.currentPos.x += static_cast<float>(std::cos(ctx.currentDir)) * distThisStep;
      ctx.currentPos.y += static_cast<float>(std::sin(ctx.currentDir)) * distThisStep;
      return std::make_unique<CStateDecelerating>();
   }
   return nullptr;
}