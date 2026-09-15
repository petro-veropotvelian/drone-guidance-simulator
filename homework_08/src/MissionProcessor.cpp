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
   config              = pConfigLoader->getConfig();
   nTimeSteps          = pTargetProvider->getTimeStepCount();
   currentTargetIdx    = 0;
   currentTimeStepIdx  = 0;
   pTargetProvider->update(0.0);
   return true;
}

MissionStep CMissionProcessor::step()
{
   MissionStep ms;
   ms.timeStepIdx = currentTimeStepIdx;
   ms.targetIdx   = currentTargetIdx;

   const double simTime = currentTimeStepIdx * pConfigLoader->getArrayTimeStep();
   pTargetProvider->update(simTime);
   ms.target = pTargetProvider->getTarget(currentTargetIdx);
   ms.dropPt = pSolver->solve(config.startPos, ms.target.currCoord, config.altitude,
                              config.accelPath, config.attackSpeed, config.ammunition);

   ++currentTargetIdx;
   if (currentTargetIdx >= pTargetProvider->getTargetCount())
   {
      currentTargetIdx = 0;
      ++currentTimeStepIdx;
   }
   return ms;
}