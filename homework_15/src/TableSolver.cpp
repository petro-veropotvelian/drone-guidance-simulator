#include "core/TableSolver.h"
#include "dto/BallisticResult.h"

BallisticResult CTableSolver::solve(float altitude, float attackSpeed,
                                    const AmmoParams& ammo)
{
   BallisticResult r;
   if (attackSpeed <= 0 || altitude <= 0 || ammo.mass <= 0 || ammo.drag <= 0)
   {
      r.status = DropPointStatus::ERR_INVALID_INPUT;
      return r;
   }
   // axis mapping: Z0=altitude, V0=attackSpeed, m,d,l - from the ammo
   const auto res = m_table.lookup(altitude, attackSpeed,
                                  ammo.mass, ammo.drag, ammo.lift);
   if (res.t <= 0.0f)
   {
      r.status = DropPointStatus::ERR_NONPOSITIVE_FLIGHT_TIME;
      return r;
   }
   if (res.hDist <= 0.0f)
   {
      r.status = DropPointStatus::ERR_NONPOSITIVE_HORIZ_DIST;
      return r;
   }
   r.status         = DropPointStatus::OK;
   r.ammoFlightTime = res.t;
   r.horizDist      = res.hDist;
   return r;
}