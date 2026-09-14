#ifndef DROPPOINTRESULT_H
#define DROPPOINTRESULT_H

#include "Coord.h"

enum  DropPointStatus
{
   OK,
   ERR_ZERO_A_COEFF,
   ERR_NONNEGATIVE_P_COEFF,
   ERR_ACOS_OUT_OF_DOMAIN,
   ERR_NONPOSITIVE_FLIGHT_TIME,
   ERR_NONPOSITIVE_HORIZ_DIST,
   ERR_HORIZ_DIST_EXCEEDS_TARGET,
   ERR_ZERO_DISTANCE_TO_TARGET,
   ERR_INVALID_INPUT
};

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