#ifndef STATEMOVING_H
#define STATEMOVING_H

#include "interfaces/IDroneState.h"
#include <memory>

// Forward declaration (used only by reference)
struct DroneContext;

class CStateMoving : public IDroneState
{
   public:
   std::unique_ptr<IDroneState> execute(DroneContext &ctx) override;
   inline const char* getName() const override { return "Moving"; }
};
#endif// STATEMOVING_H