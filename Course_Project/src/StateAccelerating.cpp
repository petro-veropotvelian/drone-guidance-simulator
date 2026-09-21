#include "common/AngleMath.h"
#include "core/Guidance.h"
#include "core/StateAccelerating.h"
#include "core/StateApproachCruise.h"
#include "core/StateMoving.h"
#include "dto/DroneCommand.h"
#include "dto/DroneContext.h"
#include "dto/DroneTelemetry.h"
#include "interfaces/IDroneState.h"

std::unique_ptr<IDroneState> CStateAccelerating::decide(DroneContext &ctx,
                                                        const DroneTelemetry &telem,
                                                        DroneCommand &outCmd)
{
   if (-1 == ctx.selTargetIndex || !ctx.selTargetDP.ok())
   {
      outCmd = DroneCommand{Drone::ACCELERATING, 0.0f};  // Hold the mode (safety case)
      return nullptr;
   }
   if (telem.accumDist >= ctx.config.accelPath)
   {
      outCmd = DroneCommand{Drone::MOVING, 0.0f};         // Reached the acceleration distance
      if (ctx.enhAlgo.enabled)
      {
         return std::make_unique<CStateApproachCruise>();
      }
      return std::make_unique<CStateMoving>();
   }
   outCmd = DroneCommand{Drone::ACCELERATING, 0.0f};      // Continue accelerating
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

