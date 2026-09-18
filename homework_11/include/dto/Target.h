#ifndef TARGET_H
#define TARGET_H
#include "Coord.h"
// Holds the dynamic state of one target between simulation steps
struct Target
{
   Coord currCoord     {};
   Coord prevCoord     {};      // target's coordinate at the previous array step
   float speed         {0.0f};  // magnitude of velocity (m/s), computed when position changes
   float direction     {0.0f};  // direction of motion (rad, from X-axis), same condition
   bool  hasMotion     {false}; // true once speed/direction have been computed at least once
   Coord prevPrevCoord {};      // coordinate two array steps back (for curvature)
   float velX          {0.0f};  // central-difference velocity (m/s)
                                // (projection onto the X-axis)
   float velY          {0.0f};  // central-difference velocity (m/s)
                                // (projection onto the Y-axis)
   float accX          {0.0f};  // central-difference acceleration (m/s^2)
                                // (projection onto the X-axis)
   float accY          {0.0f};  // central-difference acceleration (m/s^2)
                                // (projection onto the Y-axis)
   bool  hasCurvature {false};  // true once three samples are available
   float measAge      {0.0f};   // seconds since currCoord was valid (0 in array mode,
                                // grows between real-time measurements)
   float prevToCurrTimeDelta     {0.0f}; // time between prevCoord and currCoord (s)
   float prevPrevToPrevTimeDelta {0.0f}; // time between prevPrevCoord and prevCoord (s)
   unsigned int sampleCount {0}; // number of actual position measurements
                                 // received for this target (incremented for each PKT_TARGET);
                                 // for gating hasMotion/hasCurvature — check this count,
                                 // not the contents of prevCoord/prevPrevCoord
};

#endif // TARGET_H