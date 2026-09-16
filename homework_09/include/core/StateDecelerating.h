#ifndef DECELERATING_H
#define DECELERATING_H

#include "interfaces/IDroneState.h"
#include <memory>

// Forward declaration (used only by reference)
struct DroneContext;

class CStateDecelerating : public IDroneState
{
   public:
   std::unique_ptr<IDroneState> execute(DroneContext &ctx) override;
   inline const char* getName() const override { return "Decelerating"; }
};
#endif // DECELERATING_H