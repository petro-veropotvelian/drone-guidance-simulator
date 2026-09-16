#include "common/AngleMath.h"
#include "core/Guidance.h"
#include "core/StateAccelerating.h"
#include "core/StateStopped.h"
#include "core/StateTurning.h"
#include <cmath>
#include <memory>
#include "dto/Coord.h"
#include "dto/DroneContext.h"
#include "interfaces/IDroneState.h"

std::unique_ptr<IDroneState> CStateStopped::execute(DroneContext &ctx)
{
   if (-1 == ctx.selTargetIndex || !ctx.selTargetDP.ok())
   {
      return nullptr;
   }
   Coord targetWaypoint = ctx.selTargetDP.maneuverRequired
                                          ? ctx.selTargetDP.intermediatePoint
                                          : ctx.selTargetDP.dropPoint;
   double angleToTarget{0.0};
   if (getAngleToTarget(ctx.currentPos, targetWaypoint, angleToTarget))
   {
      double angleDiff {0.0};
      if (!checkTurnIsNeeded(ctx.currentDir, angleToTarget, ctx.config.turnThreshold, angleDiff))
      {
         ctx.accumDist = 0.0f;
         ctx.currentSpeed = 0.0f;
         return std::make_unique<CStateAccelerating>();
      }
      else
      {
         ctx.accumAngle = 0.0f;
         ctx.targetBearing = static_cast<float>(angle::normalizeAngle(angleToTarget));
         ctx.requiredAngle = static_cast<float>(angleDiff);
         return std::make_unique<CStateTurning>();
      }
   }
   return nullptr;
}