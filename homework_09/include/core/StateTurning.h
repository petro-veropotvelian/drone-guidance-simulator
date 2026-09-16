#ifndef STATETURNING_H
#define STATETURNING_H

#include "interfaces/IDroneState.h"
#include <memory>

// Forward declaration (used only by reference)
struct DroneContext;

class CStateTurning : public IDroneState
{
public:
   std::unique_ptr<IDroneState> execute(DroneContext &ctx) override;
   inline const char* getName() const override { return "Turning"; }
};
#endif //STATETURNING_H