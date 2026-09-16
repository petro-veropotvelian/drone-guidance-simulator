#ifndef STATEACCELERATING_H
#define STATEACCELERATING_H

#include "interfaces/IDroneState.h"
#include <memory>

// Forward declaration (used only by reference)
struct DroneContext;

class CStateAccelerating : public IDroneState
{
public:
   std::unique_ptr<IDroneState> execute(DroneContext &ctx) override;
   inline const char* getName() const override { return "Accelerating"; }
};
#endif //STATEACCELERATING_H
