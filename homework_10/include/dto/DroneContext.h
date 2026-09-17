#ifndef DRONECONTEXT_H
#define DRONECONTEXT_H
#include "Coord.h"
#include "DroneConfig.h"
#include "DropPointResult.h"

struct DroneContext
{
   DroneConfig config          {};
   Coord currentPos            {};     // current drone coordinate
   float currentDir            {0.0f}; // current drone direction
   float currentSpeed          {0.0f}; // live speed (m/s); 0 = stopped, attackSpeed = cruising
   float accumDist             {0.0f}; // distance covered so far in current accel / decel phase (m)
   float requiredAngle         {0.0f}; // signed total angle of the current turn (rad); set on TURNING entry
   float accumAngle            {0.0f}; // unsigned angle rotated so far in current TURNING phase (rad)
   float targetBearing         {0.0f}; // bearing to waypoint captured when TURNING begins (rad)
   float missionTime           {0.0f}; // planner sim-time of the current tick (s)
   float scenarioEnd           {0.0f}; // targets array duration (s); 0 = unknown
   float pendingTurnRate       {0.0f}; // turn rate (rad/s) of the command already latched for
                                       // the CURRENT interval (boundary latching delays ours by one)
   int selTargetIndex          {-1};   // index of the selected target
   Coord targetPos             {};     // coordinates of the selected target (m)
   DropPointResult selTargetDP {};     // drop point for selected target
};
#endif// DRONECONTEXT_H