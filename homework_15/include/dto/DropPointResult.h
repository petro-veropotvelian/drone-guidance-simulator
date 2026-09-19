#ifndef DROPPOINTRESULT_H
#define DROPPOINTRESULT_H

#include "Coord.h"
#include "DropPointStatus.h"

// Geometry of the drone's approach to the drop point: where it must release
// the munition and (if the target is too close) where it must first fly to
// in order to get enough run-up distance. Built by buildDropPoint() (see
// DropGeometry.h) from the drone/target positions plus the ballistic
// quantities (ammoFlightTime, horizDist) supplied by an IBallisticSolver

struct DropPointResult
{
   DropPointStatus status {DropPointStatus::ERR_INVALID_INPUT};
   Coord dropPoint          {}; // coordinates of the drop point
   Coord intermediatePoint  {}; // coordinates of intermediate point (if required)
                                // valid only when maneuverRequired == true
   double ammoFlightTime {0.0}; // ammunition flight time (s)
   double horizDist      {0.0}; // horizontal release distance (m)
   double ratio          {0.0}; // horizDist / distanceToTarget
   bool maneuverRequired {false};
   bool ok() const { return status == DropPointStatus::OK; }
};
#endif // DROPPOINTRESULT_H