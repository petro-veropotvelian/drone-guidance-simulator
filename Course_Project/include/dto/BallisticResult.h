#ifndef BALLISTICRESULT_H
#define BALLISTICRESULT_H

#include "DropPointStatus.h"

// Result of a pure ammunition-ballistics calculation: how long the munition
// falls and how far it travels horizontally while falling from the given
// altitude at the given release (attack) speed.

struct BallisticResult
{
   DropPointStatus status {DropPointStatus::ERR_INVALID_INPUT};
   double ammoFlightTime {0.0}; // ammunition flight time (s)
   double horizDist      {0.0}; // horizontal release distance (m)
   bool ok() const { return status == DropPointStatus::OK; }
};
#endif // BALLISTICRESULT_H