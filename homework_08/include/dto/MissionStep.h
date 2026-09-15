#ifndef MISSIONSTEP_H
#define MISSIONSTEP_H
#include "DropPointResult.h"
#include "Target.h"

struct MissionStep
{
   int timeStepIdx        {-1};   // index in the target-trajectory array
   int targetIdx          {-1};
   Target target          {};     // snapshot of the target at the time of processing
   DropPointResult dropPt {};
};

#endif// MISSIONSTEP_H