#ifndef DRONECONFIG_H
#define DRONECONFIG_H

namespace Drone
{
   enum CurrentState
   {
      UNKNOWN = -1,
      STOPPED,
      ACCELERATING,
      DECELERATING,
      TURNING,
      MOVING
   };
}

#endif//