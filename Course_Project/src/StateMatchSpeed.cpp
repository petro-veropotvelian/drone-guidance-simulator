#include "common/AngleMath.h"
#include "core/Guidance.h"
#include "core/StateDecelerating.h"
#include "core/StateAccelerating.h"
#include "core/StateMoving.h"
#include "core/StateMatchSpeed.h"
#include "core/StateStopped.h"
#include "dto/DroneCommand.h"
#include "dto/DroneContext.h"
#include "dto/DroneTelemetry.h"
#include <cstdio>

std::unique_ptr<IDroneState> CStateMatchSpeed::decide(DroneContext &ctx,
                                                      const DroneTelemetry &telem,
                                                      DroneCommand &outCmd)
{
   if (-1 == ctx.selTargetIndex || !ctx.selTargetDP.ok())
   {
      outCmd = DroneCommand{Drone::MOVING, 0.0f};
      return nullptr;
   }
   // comparison with the previous tick forecast
   if (ctx.hasPendingPrediction)
   {
      const float err = ctx.predictedNextPos.distance(ctx.selTarget.currCoord);
      if (err <= ctx.enhAlgo.validationTol)
      {
         ctx.consecutiveMatches++;
      }
      else
      {
         ctx.consecutiveMatches = 0;
         ctx.failedAttempts++;
      }
   }
   ctx.targetPosBuffer.push_back(ctx.selTarget.currCoord);
   if (ctx.targetPosBuffer.size() > ctx.enhAlgo.pursuitIterations)
   {
      ctx.targetPosBuffer.erase(ctx.targetPosBuffer.begin());
   }
   // a new forecast to compare on the next tick
   ctx.hasPendingPrediction = false;
   if (ctx.targetPosBuffer.size() == ctx.enhAlgo.pursuitIterations)
   {
      Coord predicted;
      if (quadraticRegressionPredict(ctx.targetPosBuffer, ctx.config.simTimeStep,
                                     ctx.config.simTimeStep, predicted))
      {
         ctx.predictedNextPos     = predicted;
         ctx.hasPendingPrediction = true;
      }
   }
   if (ctx.consecutiveMatches >= static_cast<int>(ctx.enhAlgo.validationWindow) ||
       ctx.failedAttempts >= static_cast<int>(ctx.enhAlgo.maxValidationAttempts))
   {
      std::fprintf(stderr, "[VALIDATE] t=%.2f %s (streak=%d, failed=%d)\n", ctx.missionTime,
                   ctx.consecutiveMatches >= static_cast<int>(ctx.enhAlgo.validationWindow) ? "CONFIRMED" : "FALLBACK",
                   ctx.consecutiveMatches, ctx.failedAttempts);
      ctx.navWaypoint  = ctx.selTargetDP.dropPoint;
      ctx.desiredSpeed = -1.0f;
      ctx.enhAlgo.enabled = false;
      outCmd = DroneCommand{Drone::ACCELERATING, 0.0f};
      return std::make_unique<CStateAccelerating>();
   }
   Coord waypoint;
   const float standoffDist = ctx.config.accelPath + ctx.selTargetDP.horizDist;
   if (!buildStandoffPoint(ctx.selTarget, standoffDist, waypoint))
   {
      // Defensive fallback: if the target's movement suddenly isn't set.
      // Revert to the base behavior from the current position,
      // rather than hanging with an undefined point.
      ctx.navWaypoint  = ctx.selTargetDP.dropPoint;
      ctx.desiredSpeed = -1.0f;
      outCmd = DroneCommand{Drone::MOVING, 0.0f};
      return std::make_unique<CStateMoving>();
   }
   ctx.navWaypoint  = waypoint;
   ctx.desiredSpeed = ctx.selTarget.speed;

   double angleToTarget{0.0};
   if (!getAngleToTarget(telem.pos, ctx.navWaypoint, angleToTarget))
   {
      outCmd = DroneCommand{Drone::STOPPED, 0.0f};
      return std::make_unique<CStateStopped>();
   }
   ctx.targetBearing = smoothBearing(ctx.targetBearing, angleToTarget, Drone::kBearingBlendAlpha);

   constexpr float kSpeedDeadband = 0.05f;   // m/s; to avoid jittering at boudnary
   const float diff = telem.speed - ctx.desiredSpeed;
   if (diff < -kSpeedDeadband)
   {
      outCmd = DroneCommand{Drone::ACCELERATING, 0.0f, ctx.desiredSpeed};
      m_lastName = "Accelerating";
   }
   else if (diff > kSpeedDeadband)
   {
      outCmd = DroneCommand{Drone::DECELERATING, 0.0f, ctx.desiredSpeed};
      m_lastName = "Decelerating";
   }
   else
   {
      outCmd = DroneCommand{Drone::MOVING, 0.0f, ctx.desiredSpeed};   // Speed has already matched -- keep it
      m_lastName = "Moving";
   }
   outCmd.angleSpeed = computeHeadingCorrectionAngle(ctx.config, telem, ctx.targetBearing, Drone::kGentleDeadband);
   return nullptr;
}