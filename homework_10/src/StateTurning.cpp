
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
#include <algorithm>
#include <cmath>
#include <memory>

std::unique_ptr<IDroneState> CStateTurning::decide(DroneContext &ctx,
                                                   const DroneTelemetry &telem,
                                                   DroneCommand &outCmd)
{
   if (-1 == ctx.selTargetIndex || !ctx.selTargetDP.ok())
   {
      outCmd = DroneCommand{Drone::STOPPED, 0.0f};
      return std::make_unique<CStateStopped>();
   }
   // TRACKING TURN: refresh the bearing every tick from the CURRENT drop
   // point (selectBestTarget re-solves it each tick). A turn can take several
   // seconds at low angularSpeed; aiming at the bearing captured when the
   // turn began would leave the leg pointed at a seconds-stale prediction of
   // a maneuvering target. Tracking keeps aim staleness down to just the
   // acceleration phase.
   {
      const Coord wp = ctx.selTargetDP.maneuverRequired
                           ? ctx.selTargetDP.intermediatePoint
                           : ctx.selTargetDP.dropPoint;
      double freshBearing = 0.0;
      if (getAngleToTarget(telem.pos, wp, freshBearing))
      {
         ctx.targetBearing = static_cast<float>(angle::normalizeAngle(freshBearing));
      }
   }
   const double remaining = angle::normalizeAngle(ctx.targetBearing - telem.direction);
   // Boundary latching runs our command one interval AFTER the measurement:
   // the previously commanded rate is still rotating the drone during the
   // current interval. Subtract that in-flight rotation, or a proportional
   // law with one-sample delay sits on the stability margin and oscillates.
   const double effRemaining =
       remaining - static_cast<double>(ctx.pendingTurnRate) * ctx.config.simTimeStep;
   // Deadband: aligned within tolerance -> stop turning. Kept well below
   // turnThreshold so CStateMoving won't immediately ask for another turn.
   const double kDeadband = 0.02;
   if (std::fabs(effRemaining) <= kDeadband)
   {
      outCmd = DroneCommand{Drone::ACCELERATING, 0.0f};
      return std::make_unique<CStateAccelerating>();
   }

   // Proportional rate, saturated to +/- angularSpeed. Far from target this is
   // full rate; close in it ramps down so the approach is gentle.
   const double wMax    = ctx.config.angularSpeed;
   const double rateCmd = effRemaining / ctx.config.simTimeStep;   // rad/s wanted
   const double angleSpeed = std::clamp(rateCmd, -wMax, wMax);

   outCmd = DroneCommand{Drone::TURNING, static_cast<float>(angleSpeed)};
   return nullptr;
}
