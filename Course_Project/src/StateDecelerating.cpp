#include "common/AngleMath.h"
#include "core/Guidance.h"
#include "core/StateDecelerating.h"
#include "core/StateStopped.h"
#include "dto/DroneCommand.h"
#include "dto/DroneContext.h"
#include "dto/DroneTelemetry.h"
#include "interfaces/IDroneState.h"

std::unique_ptr<IDroneState> CStateDecelerating::decide(DroneContext &ctx,
                                                        const DroneTelemetry &telem,
                                                        DroneCommand &outCmd)
{
   if (-1 == ctx.selTargetIndex || !ctx.selTargetDP.ok())
   {
      outCmd = DroneCommand{Drone::DECELERATING, 0.0f};  // Hold the mode (safety case)
      return nullptr;
   }
   // Phase ends when the braking distance is covered or speed hits zero.
   if (telem.accumDist >= ctx.config.accelPath || telem.speed <= 0.0f)
   {
      outCmd = DroneCommand{Drone::STOPPED, 0.0f};
      return std::make_unique<CStateStopped>();
   }
   outCmd = DroneCommand{Drone::DECELERATING, 0.0f};      // Continue decelerating
   double freshBearing = 0.0;
   if (getAngleToTarget(telem.pos, ctx.navWaypoint, freshBearing))
   {
      ctx.targetBearing = smoothBearing(ctx.targetBearing, freshBearing, Drone::kBearingBlendAlpha);
   }
   double angleDiff = 0.0;
   if (!checkTurnIsNeeded(telem.direction, ctx.targetBearing, ctx.config.turnThreshold, angleDiff))
   {
      outCmd.speedSetpoint = ctx.desiredSpeed;
   }
   return nullptr;
}