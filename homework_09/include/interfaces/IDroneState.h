#ifndef IDRONESTATE_H
#define IDRONESTATE_H

#include <memory>

// Forward declaration (used only by reference)
struct DroneContext; 
class IDroneState
{
public:
   virtual ~IDroneState() = default;
   virtual std::unique_ptr<IDroneState> execute(DroneContext &ctx) = 0;
   virtual const char* getName() const = 0;
};
#endif// IDRONESTATE_H