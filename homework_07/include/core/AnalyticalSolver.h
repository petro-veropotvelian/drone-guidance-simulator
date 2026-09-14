#ifndef ANALYTICALSOLVER_H
#define ANALYTICALSOLVER_H

#include "interfaces/IBallisticSolver.h"

// Forward declarations
struct Coord;
struct DropPointResult;

class CAnalyticalSolver : public IBallisticSolver
{
public:
   CAnalyticalSolver()
   {
   }
   ~CAnalyticalSolver()
   {  
   }
   virtual DropPointResult solve(const Coord &dronePos, const Coord &targetPos,
                                 float altitude, float accelPath, float attackSpeed,
                                 const AmmoParams &ammo) override;
};

#endif // ANALYTICALSOLVER_H