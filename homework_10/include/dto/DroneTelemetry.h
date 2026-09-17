#ifndef DRONETELEMETRY_H
#define DRONETELEMETRY_H

#include "Coord.h"
#include "DroneCommand.h" // DroneState

// Snapshot of the drone's kinematic state, published by CDronePhysics
// under a mutex and read by the planner via getTelemtry()
struct DroneTelemetry
{
   Coord      pos       {};               // position (m)
   float      speed     {0.0f};           // scalar speed (m/s)
   float      direction {0.0f};           // heading (rad), valid even at v == 0
   float      accumDist {0.0f};           // distance accrued during the current phase
   float      accumAngle{0.0f};           // angle accrued in the current turn
   DroneState mode      {Drone::STOPPED}; // mode physics is integrating
   double     simTime   {0.0};            // integrated sim-time (s) since initialize()
};

#endif // DRONETELEMETRY_H