#ifndef IBALLISTICSOLVER_H
#define IBALLISTICSOLVER_H

#include "dto/AmmoParams.h"
#include "dto/DropPointResult.h"

namespace BallisticSolver 
{
   enum SolverType : int
   {
      ANALYTICAL,
      TABLE,
      UNKNOWN
      };
}
class IBallisticSolver
{
public:
   virtual ~IBallisticSolver() {}
   virtual DropPointResult solve(const Coord &dronePos, const Coord &targetPos,
                                 float altitude, float accelPath, float attackSpeed,
                                 const AmmoParams &ammo) = 0;
};
#endif // IBALLISTICSOLVER_H