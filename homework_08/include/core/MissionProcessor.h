#ifndef MISSIONPROCESSOR_H
#define MISSIONPROCESSOR_H

#include "dto/DropPointResult.h"
#include "dto/DroneConfig.h"
#include "dto/MissionStep.h"
#include "interfaces/IBallisticSolver.h"
#include "interfaces/IConfigLoader.h"
#include "interfaces/ITargetProvider.h"

class CMissionProcessor
{
private:
   // NOTE: pointers below are NON-OWNING. Lifetime is managed by main()
   // (or by the factory call site that created them).
   IBallisticSolver* pSolver;
   ITargetProvider*  pTargetProvider;
   IConfigLoader*    pConfigLoader;
   DroneConfig       config;
   int               currentTargetIdx   {0};
   int               currentTimeStepIdx {0};
   int               nTimeSteps         {0};
public:
   CMissionProcessor(IBallisticSolver* pS, ITargetProvider *pT, IConfigLoader* pCL)
      : pSolver(pS), pTargetProvider(pT), pConfigLoader(pCL)
   {
   }

   bool init();
   // true while there are remaining time steps to process
   bool hasNext() const { return currentTimeStepIdx < nTimeSteps; }
   MissionStep step(); // iterates targets within a time step, advances time step when all targets done

   void reset()
   {
      currentTargetIdx   = 0;
      currentTimeStepIdx = 0;
      pTargetProvider->update(0.0);
   }

   void changeSolver(IBallisticSolver* pBS) { pSolver = pBS; }

   ~CMissionProcessor() = default;
};
#endif // MISSIONPROCESSOR_H