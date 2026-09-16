#ifndef STATESTOPPED_H
#define STATESTOPPED_H

#include "interfaces/IDroneState.h"
#include <memory>

// Forward declaration (used only by reference)
struct DroneContext;

class CStateStopped : public IDroneState
{
public:
   std::unique_ptr<IDroneState> execute(DroneContext &ctx) override;
   inline const char* getName() const override { return "Stopped"; }
};
#endif//STATESTOPPED_H