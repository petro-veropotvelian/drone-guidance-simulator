#ifndef DRONECONFIG_H
#define DRONECONFIG_H
#include "AmmoParams.h"
#include "Coord.h"

namespace Drone
{
   enum CurrentState
   {
      UNKNOWN = -1,
      STOPPED,
      ACCELERATING,
      DECELERATING,
      TURNING,
      MOVING
   };

   // Restart threshold for an approach (Moving -> Decelerating -> Turning), intentionally
   // much wider than turnThreshold: restarting an approach is a costly action
   // (braking + full turn + new acceleration), so it is justified only
   // for a truly large deviation (the target abruptly changed trajectory),
   // not for natural aim jitter between adjacent prediction tic
   constexpr double kApproachAbortAngle =  0.7854; //45 deg
   // A threshold much smaller than m_limits.turnThreshold — the one passed as
   // deadbandOverride to computeHeadingControl() for a soft on-the-fly heading
   // correction (ACCELERATING/DECELERATING/MOVING).
   constexpr double kGentleDeadband = 0.0125;

   // Blend factor for smoothing ctx.targetBearing tick-to-tick (see
   // smoothBearing() in Guidance.h): 1.0 = no smoothing, smaller = more
   // damping of jitter between successive drop-point re-convergences.
   // Swept empirically across scenarios; no single value was best for all
   // (Lissajous complex preferred ~0.3, Cardioids ~0.1, Extremal ~0.05) -
   // 0.2 is a reasonable balance, not an optimum. Revisit if a per-scenario
   // or curvature-adaptive value (see Target::hasCurvature) is wanted later.
   constexpr float kBearingBlendAlpha = 0.2f;
}

struct DroneConfig
{
   Coord startPos       {};       // start positon (x, y) (m)
   float altitude       {0.0f};   // altitude (z) (m)
   float initialDir     {0.0f};   // initial direction (rad)
   float attackSpeed    {0.0f};   // attack (maximum) speed (m/s)
   float accelPath      {0.0f};   // acceleration distance (m)
   AmmoParams ammunition    {};   // selected ammunition
   float simTimeStep    {0.0f};   // simulation time step (s)
   float physicsTimeStep{0.0f};   // physics sub-step (s); planner tick = N*this
   float hitRadius      {0.0f};   // radius of impact (m)
   float angularSpeed   {0.0f};   // angular speed (rad/s)
   float turnThreshold  {0.0f};   // turn threshold (ra)
};
#endif//