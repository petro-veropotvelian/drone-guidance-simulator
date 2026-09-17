#ifndef DRONEPHYSICS_H
#define DRONEPHYSICS_H

#include "concurrent/ThreadSafeQueue.h"
#include "dto/Coord.h"
#include "dto/DroneCommand.h"
#include "dto/DroneConfig.h"
#include "dto/DroneTelemetry.h"
#include <atomic>
#include <condition_variable>
#include <mutex>
#include <thread>


// Owns the drone's kinematic state (position, heading,
// speed and the phase accumulators) and integrates it one
// step at a time according to the mode carried by a DroneCommand.

class CDronePhysics
{
public:

   explicit CDronePhysics(double tickPeriod = 0.0);
   ~CDronePhysics();
   CDronePhysics(const CDronePhysics&)            = delete;
   CDronePhysics& operator=(const CDronePhysics&) = delete;
   CDronePhysics(CDronePhysics&&)                 = delete;
   CDronePhysics& operator=(CDronePhysics&&)      = delete;

   // Must be called before start() (writes live state with no thread running).
   void initialize(const DroneConfig &cfg, Coord startPos, float initialDir);

   // --- thread body & coordination (std::thread owned by main) ---
   void run();                                   // parks until start(), then self-paces
   void start();                                 // release the parked loop
   bool isThreadReady() const { return m_ready.load(); }
   void requestStop();                           // end the loop

   // Planner -> physics: enque a command (thread-safe via the queue)
   void sendCommand(const DroneCommand &cmd) { m_cmdQueue.push(cmd); }

   // Integrate one step in the mode carried by cmd.
   // Applies enterMode() on a mode change, then integrates.
   void step(const DroneCommand& cmd);

   DroneTelemetry getTelemetry() const;

   // The single WORLD CLOCK of the simulation: integrated sim-seconds.
   // The target provider stamps its snapshots with this time, so targets and
   // the drone live on one time base (as in the single-threaded HW9).
   double simTime() const { return m_simTimePub.load(std::memory_order_relaxed); }

   // Boundary-snapshot access for the planner (see m_bSnap above).
   long long boundaryIndex() const { return m_boundaryIdx.load(); }
   bool getBoundary(long long k, DroneTelemetry &out) const;

   // [PHYSICS-THREAD-ONLY] These read the LIVE state with no lock. Safe only
   // while no other thread runs. The planner must use getTelemetry() instead;
   // these go away when the states stop touching physics directly.
   Coord      position()   const { return m_pos; }
   float      direction()  const { return m_dir; }
   float      speed()      const { return m_speed; }
   float      accumDist()  const { return m_accumDist; }
   float      accumAngle() const { return m_accumAngle; }
   DroneState mode()       const { return m_mode; }


private:
   void publishTelemetry();            // build snapshot, store under m_mutex
   DroneTelemetry telemetry() const;   // build snapshot from live state (no lock)

   void enterMode(DroneState newMode);
   void integrateAccelerating(float dt);
   void integrateDecelerating(float dt);
   void integrateMoving(float dt);
   void integrateTurning(float dt, float signedAngleSpeed);

   // --- live tate: physics thread only ---
   DroneConfig          m_config     {};
   Coord                m_pos        {};
   float                m_dir        {0.0f};
   float                m_speed      {0.0f};
   float                m_accumDist  {0.0f};
   float                m_accumAngle {0.0f};
   DroneState           m_mode       {Drone::STOPPED};
   double               m_tickPeriod {0.0};
   double               m_simTime    {0.0};  // sim-seconds integrated so far
   std::atomic<double>  m_simTimePub {0.0};  // same, readable from other threads
   // Boundary snapshots: the PHYSICS thread freezes its pose exactly when
   // m_simTime crosses each multiple of simTimeStep. The planner then logs
   // slot k, so a logged step is exactly one simTimeStep of physics even if
   // the planner thread gets preempted around the boundary (ring keeps the
   // last kBoundaryRing boundaries).
   static constexpr int kBoundaryRing = 64;
   DroneTelemetry       m_bSnap[kBoundaryRing] {};
   long long            m_bIdx [kBoundaryRing];        // which k each slot holds
   std::atomic<long long> m_boundaryIdx {-1};          // newest recorded k

   int                  m_substepsPerTick {1};
   // --- shared across threads ---
   DroneTelemetry       m_published{};

   mutable std::mutex   m_mutex;             // guards m_published only
   std::atomic<bool>    m_running{false};
   std::atomic<bool>    m_ready  {false};    // thread up & parked
   bool                 m_started{false};    // guarded by m_startMx
   std::mutex           m_startMx;
   std::condition_variable m_startCv;
   CThreadSafeQueue<DroneCommand> m_cmdQueue;
};

#endif // DRONEPHYSICS_H
