#ifndef STATEMATCHSPEED_H
#define STATEMATCHSPEED_H

#include "interfaces/IDroneState.h"
#include <memory>

struct DroneCommand;
struct DroneContext;
struct DroneTelemetry;
// Enhanced algorithm's speed-matching / standoff phase. Unlike
// the other enhanced states, the command issued here genuinely changes
// tick-to-tick (Accelerating / Decelerating / Moving, depending on the
// current vs. desired speed) - so, unlike a fixed getName(), it has to 
// remember which command decide() actually issued THIS tick and report that.
class CStateMatchSpeed : public IDroneState
{
public:
   std::unique_ptr<IDroneState> decide(DroneContext &ctx,
                                       const DroneTelemetry &telem,
                                       DroneCommand &outCmd) override;
   // "Moving", not something enhanced-specific: getName() feeds stateCode()
   // in MissionJsonWriter, which only recognizes the five baseline names.
   inline const char* getName() const override { return m_lastName; }
private:
   const char* m_lastName {"Moving"};   // safe default before the first decide() call
};

#endif// STATEMATCHSPEED_H