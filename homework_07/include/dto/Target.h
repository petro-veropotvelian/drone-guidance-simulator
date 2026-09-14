#ifndef TARGET_H
#define TARGET_H
#include "Coord.h"
// Holds the dynamic state of one target between simulation steps
struct Target
{
   Coord currCoord    {};  
   Coord prevCoord    {};      // target's coordinate at the previous array step    
   float speed        {0.0f};  // magnitude of velocity (m/s), computed when position changes
   float direction    {0.0f};  // direction of motion (rad, from X-axis), same condition
   int   prevArrayIdx {-1};    // array index that was active at the previous simulation step
   bool  hasMotion    {false}; // true once speed/direction have been computed at least once
};

#endif // TARGET_H