#ifndef DROPGEOMETRY_H
#define DROPGEOMETRY_H

#include "dto/Coord.h"
#include "dto/DropPointResult.h"
// Function that calculates the coordinates of the drop point based
// on the munition's fall time from a given altitude (flightTime),
// the horizontal distance the munition will travel when falling from
// that altitude (horizDist), the drone's coordinates (dronePos), the
// target's coordinates (targetPos), and the length of the acceleration
// path to the specified release speed (accelPath)
DropPointResult buildDropPoint(double horizDist,
                               double flightTime,
                               const Coord &dronePos,
                               const Coord &targetPos,
                               float accelPath);
#endif // DROPGEOMETRY_H