#include "common/AngleMath.h"
#include "core/Guidance.h"
#include "core/StateAccelerating.h"
#include "core/StateStopped.h"
#include "core/StateTurning.h"
#include "dto/Coord.h"
#include "dto/DroneCommand.h"
#include "dto/DroneContext.h"
#include "dto/DroneTelemetry.h"
#include "interfaces/IDroneState.h"
#include <memory>

std::unique_ptr<IDroneState> CStateStopped::decide(DroneContext &ctx,
                                                   const DroneTelemetry &telem,
                                                   DroneCommand &outCmd)
{
   if (-1 == ctx.selTargetIndex || !ctx.selTargetDP.ok())
   {
      outCmd = DroneCommand{Drone::STOPPED, 0.0f};  // Hold the mode (safety case)
      return nullptr;
   }
   Coord targetWaypoint = ctx.selTargetDP.maneuverRequired
                                          ? ctx.selTargetDP.intermediatePoint
                                          : ctx.selTargetDP.dropPoint;
   double angleToTarget{0.0};
   if (getAngleToTarget(telem.pos, targetWaypoint, angleToTarget))
   {
      double angleDiff{0.0};
      if (!checkTurnIsNeeded(telem.direction, angleToTarget, ctx.config.turnThreshold, angleDiff))
      {
         outCmd = DroneCommand{Drone::ACCELERATING, 0.0f};
         return std::make_unique<CStateAccelerating>();
      }
      ctx.targetBearing = static_cast<float>(angle::normalizeAngle(angleToTarget));
      ctx.requiredAngle = static_cast<float>(angleDiff);
      outCmd = DroneCommand{Drone::TURNING, 0.0f}; 
      return std::make_unique<CStateTurning>();
   }
   outCmd = DroneCommand{Drone::STOPPED, 0.0f};      // Continue current stay
   return nullptr;
}