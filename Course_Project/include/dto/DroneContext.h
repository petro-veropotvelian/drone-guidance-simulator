#ifndef DRONECONTEXT_H
#define DRONECONTEXT_H
#include "Coord.h"
#include "DroneConfig.h"
#include "DropPointResult.h"
#include "EnhancedAlgoParams.h"
#include "dto/Target.h"
#include <vector>

struct DroneContext
{
   DroneConfig config          {};
   EnhancedAlgoParams enhAlgo  {};
   Coord currentPos            {};       // current drone coordinate
   float currentDir            {0.0f};   // current drone direction
   float currentSpeed          {0.0f};   // live speed (m/s); 0 = stopped, attackSpeed = cruising
   float accumDist             {0.0f};   // distance covered so far in current accel / decel phase (m)
   float requiredAngle         {0.0f};   // signed total angle of the current turn (rad); set on TURNING entry
   float accumAngle            {0.0f};   // unsigned angle rotated so far in current TURNING phase (rad)
   float targetBearing         {0.0f};   // bearing to waypoint captured when TURNING begins (rad)
   float missionTime           {0.0f};   // planner sim-time of the current tick (s)
   float scenarioEnd           {0.0f};   // targets array duration (s); 0 = unknown
   float pendingTurnRate       {0.0f};   // turn rate (rad/s) of the command already latched for
                                         // the CURRENT interval (boundary latching delays ours by one)
   int selTargetIndex          {-1};     // index of the selected target
   Coord targetPos             {};       // coordinates of the selected target (m)
   Target selTarget            {};       // selected target
   DropPointResult selTargetDP {};       // drop point for selected target
   Coord navWaypoint           {};       // the point to fly to, - set during phase I step(),
                                         // read by state classes derived from IDroneState
   float desiredSpeed         {-1.0f};   // desired speed for the enhanced algorithm; -1 = not set
   std::vector<Coord> targetPosBuffer;   // sliding window of target positions for regression
                                         // targetPosBuffer[0] - oldest, [.back()] - newest
   Coord predictedNextPos      {};       // forecast made during the previous tick - compare it with the
                                         // the current coordingate
   bool hasPendingPrediction   {false};  // is there anything to compare (false on the initial ticks)
   int consecutiveMatches      {0};      // series of matches in a row
   int failedAttempts          {0};      // how many times did the series break
};
#endif// DRONECONTEXT_H