#ifndef MISSIONSTEP_H
#define MISSIONSTEP_H
#include "Coord.h"
#include "DropPointResult.h"
#include <string>

struct MissionStep
{
   int stepIdx            {0};     // simulation step number
   double simTime         {0.0};   // simulation time (s)
   Coord dronePos         {};      // drone's position at the end of step
   float droneDir         {0.0f};  // drone's direction at the end of step
   float droneSpeed       {0.0f};  // drone's speed at the end of the step
   std::string stateName;          // drone's states name at the current step
   int selectedTgtIdx     {-1};    // index of the selected target
   bool wasAmmoDropped    {false}; // was ammo dropped at the current step
   DropPointResult dropPt {};      // drop point for the selected target (has value, only
                                   // if an ammo drop occured)
   Coord targetPos {};
};

#endif// MISSIONSTEP_H