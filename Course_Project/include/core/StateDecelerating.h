#ifndef DECELERATING_H
#define DECELERATING_H

#include "interfaces/IDroneState.h"
#include <memory>

// Forward declarations (used only by reference)
struct DroneCommand;
struct DroneContext;
struct DroneTelemetry;

class CStateDecelerating : public IDroneState
{
   public:

   std::unique_ptr<IDroneState> decide(DroneContext &ctx,
                                       const DroneTelemetry &telem,
                                       DroneCommand &outCmd)  override;
   inline const char* getName() const override { return "Decelerating"; }
};
#endif // DECELERATING_H