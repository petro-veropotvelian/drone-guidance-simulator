#ifndef DRONECOMMAND_H
#define DRONECOMMAND_H

#include "DroneConfig.h" // for Drone::CurrentState

// Mode the physics layer should integrate. Alias onto the existing enum so we
// do not introduce a second, competing state enumeration.
using DroneState = Drone::CurrentState;

// Command sent from MissionProcessor -> DronePhysics.
// The struct carries only the desired mode plus the turn rate; it does
// NOT carry a target bearing or waypoint. The physics layer stays "dumb": it
// integrates the given mode for one step and nothing more.
struct DroneCommand
{
   DroneState state      {Drone::STOPPED}; // mode to integrate this step
   float      angleSpeed {0.0f};           // signed angular velocity (rad/s),
                                           // used only in the TURNING mode
};


#endif // DRONECOMMAND_H