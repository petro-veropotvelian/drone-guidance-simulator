#ifndef GEO_REF_H
#define GEO_REF_H

#include "dto/Coord.h"
#include <cstdint>

struct GeoPos { int32_t latE7; int32_t lonE7; };

struct GeoRef
{
   double lat0Deg {50.4501};
   double lon0Deg {30.5234};

   GeoPos toGlobal(const Coord &local) const;
};

uint16_t headingToCompassCdeg(float dirRad);  // for hdg
float    headingToYawRad(float dirRad); 
#endif // GEO_REF_H