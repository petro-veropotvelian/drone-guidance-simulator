#ifndef STATEAPPROACHCRUISE_H
#define STATEAPPROACHCRUISE_H
#include "interfaces/IDroneState.h"
#include <memory>

struct DroneCommand;
struct DroneContext;
struct DroneTelemetry;

// Enhanced algorithm's cruise-to-target-proximity phase. Mirrors
// CStateMoving's steering (heading correction, abort-angle) but exits on a
// different criterion: raw distance to the target vs accelPath + horizDist,
// not the maneuverRequired/dropPoint logic specific to the baseline's
// direct approach.
class CStateApproachCruise : public IDroneState
{
public:
   std::unique_ptr<IDroneState> decide(DroneContext &ctx,
                                       const DroneTelemetry &telem,
                                       DroneCommand &outCmd) override;
   // "Moving", not something enhanced-specific: getName() feeds stateCode()
   // in MissionJsonWriter, which only recognizes the five baseline names.
   inline const char* getName() const override { return "Moving"; }
};

#endif // STATEAPPROACHCRUISE_H