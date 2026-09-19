#ifndef IBALLISTICSOLVER_H
#define IBALLISTICSOLVER_H

#include "dto/AmmoParams.h"
#include "dto/BallisticResult.h"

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
   // Pure ammunition ballistics: given the drone's altitude and release
   // (attack) speed and the ammunition's aerodynamic parameters, computes
   // how long the munition falls and how far it travels horizontally.
   virtual BallisticResult solve(float altitude, float attackSpeed,
                                 const AmmoParams &ammo) = 0;
};
#endif // IBALLISTICSOLVER_H