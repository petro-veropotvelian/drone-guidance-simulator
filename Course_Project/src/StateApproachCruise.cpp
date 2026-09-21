#include "common/AngleMath.h"
#include "core/Guidance.h"
#include "core/StateApproachCruise.h"
#include "core/StateDecelerating.h"
#include "core/StateMatchSpeed.h"
#include "core/StateMoving.h"
#include "core/StateStopped.h"
#include "dto/DroneCommand.h"
#include "dto/DroneContext.h"
#include "dto/DroneTelemetry.h"

std::unique_ptr<IDroneState> CStateApproachCruise::decide(DroneContext &ctx,
                                                          const DroneTelemetry &telem,
                                                          DroneCommand &outCmd)
{
   if (-1 == ctx.selTargetIndex || !ctx.selTargetDP.ok())
   {
      outCmd = DroneCommand{Drone::MOVING, 0.0f};  // Hold the mode (safety case)
      return nullptr;
   }

   // Exit into the speed-match phase once close enough that,
   // after re-accelerating (accelPath) and covering the ballistic release
   // distance (horizDist), the drone lands right at the release point -
   // the SAME sum used to build the standoff point itself, so the two
   // stay consistent by construction rather than as two independent numbers.
   const float distToTarget = (ctx.targetPos - telem.pos).magnitude();
   if (distToTarget <= ctx.config.accelPath + ctx.selTargetDP.horizDist)
   {
      outCmd = DroneCommand{Drone::MOVING, 0.0f};
      return std::make_unique<CStateMatchSpeed>();
   }

   double angleToTarget{0.0};
   if (!getAngleToTarget(telem.pos, ctx.navWaypoint, angleToTarget))
   {
      outCmd = DroneCommand{Drone::STOPPED, 0.0f};
      return std::make_unique<CStateStopped>();
   }
   ctx.targetBearing = smoothBearing(ctx.targetBearing, angleToTarget, Drone::kBearingBlendAlpha);
   double angleDiff = 0.0;
   if (checkTurnIsNeeded(telem.direction, ctx.targetBearing,
                         Drone::kApproachAbortAngle, angleDiff))
   {
      ctx.requiredAngle = static_cast<float>(angleDiff);
      outCmd = DroneCommand{Drone::DECELERATING, 0.0f};
      return std::make_unique<CStateDecelerating>();
   }
   outCmd = DroneCommand{Drone::MOVING, 0.0f};
   outCmd.angleSpeed = computeHeadingCorrectionAngle(ctx.config, telem, ctx.targetBearing, Drone::kGentleDeadband);
   return nullptr;
}