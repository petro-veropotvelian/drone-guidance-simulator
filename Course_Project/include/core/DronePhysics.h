#ifndef DRONEPHYSICS_H
#define DRONEPHYSICS_H

#include "dto/Coord.h"
#include "dto/DroneCommand.h"
#include "dto/DroneConfig.h"
#include "dto/DroneTelemetry.h"

// Owns the drone's kinematic state (position, heading,
// speed and the phase accumulators) and integrates it one
// step at a time according to the mode carried by a DroneCommand.
//
// Single-threaded by design: MissionProcessor calls advanceOneTick()
// directly, on its own thread, function-call style. There is no
// internal thread, no queue, no synchronization primitive here - none
// of that bought any real overlap (the caller always waits for the
// result), only the risk and overhead of concurrency.
class CDronePhysics
{
public:

   CDronePhysics()  = default;
   ~CDronePhysics() = default;
   CDronePhysics(const CDronePhysics&)            = delete;
   CDronePhysics& operator=(const CDronePhysics&) = delete;
   CDronePhysics(CDronePhysics&&)                 = delete;
   CDronePhysics& operator=(CDronePhysics&&)      = delete;

   void initialize(const DroneConfig &cfg, Coord startPos, float initialDir);

   // Integrate one step in the mode carried by cmd.
   // Applies enterMode() on a mode change, then integrates.
   void step(const DroneCommand& cmd);

   // Runs exactly one planner tick (m_substepsPerTick physics sub-steps)
   // using `cmd`, and returns the resulting telemetry directly.
   DroneTelemetry advanceOneTick(const DroneCommand &cmd);

   DroneTelemetry getTelemetry() const { return telemetry(); }

private:
   DroneTelemetry telemetry() const;   // build snapshot from live state

   void enterMode(DroneState newMode, float speedSetpoint);
   void integrateAccelerating(float dt, float speedSetpoint, float signedAngleSpeed);
   void integrateDecelerating(float dt, float speedSetpoint, float signedAngleSpeed);
   void integrateMoving(float dt, float signedAngleSpeed);
   void integrateTurning(float dt, float signedAngleSpeed);

   DroneConfig          m_config     {};
   Coord                m_pos        {};
   float                m_dir        {0.0f};
   float                m_speed      {0.0f};
   float                m_accumDist  {0.0f};
   float                m_accumAngle {0.0f};
   DroneState           m_mode       {Drone::STOPPED};
   double               m_simTime    {0.0};  // sim-seconds integrated so far
   int                  m_substepsPerTick {1};
};

#endif // DRONEPHYSICS_H
