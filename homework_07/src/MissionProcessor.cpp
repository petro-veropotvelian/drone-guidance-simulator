#include "core/MissionProcessor.h"
#include "dto/DropPointResult.h"
#include "dto/MissionStep.h"
#include "dto/Target.h"

bool CMissionProcessor::init()
{
   if (!pConfigLoader || !pTargetProvider || !pSolver)
   {
      return false;
   }
   config = pConfigLoader->getConfig();
   pTargetProvider->update(0.0);
   currentIdx = 0;
   return true;
}

MissionStep CMissionProcessor::step()
{
   MissionStep ms;
   ms.targetIdx = currentIdx;
   ms.target = pTargetProvider->getTarget(currentIdx);
   ms.dropPt = pSolver->solve(config.startPos, ms.target.currCoord, config.altitude,
                              config.accelPath, config.attackSpeed, config.ammunition);
   ++currentIdx;
   return ms;
}