#ifndef ANALYTICALSOLVER_H
#define ANALYTICALSOLVER_H

#include "interfaces/IBallisticSolver.h"

// Forward declarations
struct BallisticResult;

class CAnalyticalSolver : public IBallisticSolver
{
public:
   CAnalyticalSolver()
   {
   }
   ~CAnalyticalSolver()
   {  
   }
   virtual BallisticResult solve(float altitude, float attackSpeed,
                                 const AmmoParams &ammo) override;
};

#endif // ANALYTICALSOLVER_H