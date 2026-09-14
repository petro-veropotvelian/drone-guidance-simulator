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
   int               currentIdx {0};
public:
   CMissionProcessor(IBallisticSolver* pS, ITargetProvider *pT, IConfigLoader* pCL)
      : pSolver(pS), pTargetProvider(pT), pConfigLoader(pCL)
   {
   }

   bool init(/*const char* configSource*/);
   bool hasNext() const { return currentIdx < pTargetProvider->getTargetCount(); }
   MissionStep step(); // uses currentIdx, increments it

   void reset () { currentIdx = 0; }

   void changeSolver(IBallisticSolver* pBS) { pSolver = pBS; }

   ~CMissionProcessor() = default;
};
#endif // MISSIONPROCESSOR_H