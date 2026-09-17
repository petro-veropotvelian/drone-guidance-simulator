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
   float timeScale      {1.0f};   // sim-speed multiplier (wall pacing = step/timeScale)
   float targetTimeStep {0.05f};  // provider tick (s): how often targets advance
   float hitRadius      {0.0f};   // radius of impact (m)
   float angularSpeed   {0.0f};   // angular speed (rad/s)
   float turnThreshold  {0.0f};   // turn threshold (ra)
};
#endif//