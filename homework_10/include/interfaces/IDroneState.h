#ifndef IDRONESTATE_H
#define IDRONESTATE_H

#include <memory>

// Forward declarations (used only by reference)
struct DroneCommand;
struct DroneContext;
struct DroneTelemetry;
class IDroneState
{
public:
   virtual ~IDroneState() = default;
   // Check the telemetry snapshot and mission context,
   // write the command for the physics (outCmd) and return the next
   // state (nullptr = stay).
   virtual std::unique_ptr<IDroneState> decide(DroneContext &ctx,
                                               const DroneTelemetry &telem,
                                               DroneCommand &outCmd) = 0;
   virtual const char* getName() const = 0;
};
#endif// IDRONESTATE_H