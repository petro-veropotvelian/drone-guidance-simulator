#ifndef AUTOPILOT_H
#define AUTOPILOT_H

#include "dto/AmmoParams.h"
#include "dto/DroneConfig.h"
#include "dto/DropPointResult.h"
#include "dto/Target.h"
#include "interfaces/IBallisticSolver.h"

#include <array>
#include <memory>
#include <vector>

// The telemetry used by the autopilot is NOT dlink::Telemetry (the protocol
// DTO from drone_link.h)
struct AutopilotTelemetry
{
   Coord pos     {};      // current drone position (m)
   float alt     {0.0f};  // altitude (height) (m) -- needed for IBallisticSolver::solve()
   float speed   {0.0f};  // current drone speed (m/s)
   float dir     {0.0f};  // direction (rad)
   float timeSec {0.0f};  // time from start (s) [t_ms/1000]
};

// Control command + release flag for this tick -- what is sent back
// to PKT_CONTROL and onto the DROP line.
struct AutopilotDecision
{
   float accel      {0.0f}; // [-1..1], 1 = full acceleration, -1 = brake  [-1..1]
   float turnRate   {0.0f}; // [-1..1], sign -- direction of rotation
   bool  shouldDrop {false};
};

// Snapshot of internal state after a single step() tick — for logging only
// CAutopilot itself does not write anything — I/O remains the responsibility
// of main.cpp; this struct simply exposes the data needed for recording externally
struct AutopilotStepInfo
{
   Drone::CurrentState state            {Drone::UNKNOWN};
   int                 selectedTargetIndex {-1};
   Coord               dropPoint         {}; // where the drone is heading (dp.dropPoint)
   Coord               aimPoint          {}; // where the munition would land if dropped right now
   Coord               predictedTarget   {}; // predicted interception point of the target
};


// Physical limits of the drone from PKT_CONFIG --- NOT dlink::DroneCfg
// directly (the same principle of protocol-independence as AutopilotTelemetry).
struct AutopilotLimits
{
   float attackSpeed      {0.0f};
   float accelerationPath {0.0f};
   float angularSpeed     {0.0f};
   float turnThreshold    {0.0f};
   float timeStep         {0.0f};
};

// Main class that implements drone control: knows the munition, targets,
// and current telemetry, and issues the control command for this tick.
class CAutopilot
{
public:
   explicit CAutopilot(std::unique_ptr<IBallisticSolver> solver);

   // PKT_AMMO arrives once, immediately after START.
   void setAmmo(const AmmoParams &ammo, float hitRadius, int nTargets);

   void setLimits(const AutopilotLimits &limits)
   { 
      m_limits = limits;
      m_hasLimits = true;
   }

   // PKT_TARGET arrives periodically, one packet per target (by id).
   void updateTarget(int id, const Coord &pos);

   // Called on every PKT_TELEMETRY. Returns the decision for this tick.
   AutopilotDecision step(const AutopilotTelemetry &telem);

   // Compute turnRate for movement toward a given course
   AutopilotDecision computeHeadingControl(const AutopilotTelemetry &telem,
                                           double desiredHeadingRad,
                                           double deadbandOverride = -1.0) const;
   // Computre acceleration for movement along a given direction
   AutopilotDecision computeAcceleratingControl(const AutopilotTelemetry &telem) /* const*/;
   // Computre deceleration for movement along a given direction
   AutopilotDecision computeDeceleratingControl(const AutopilotTelemetry &telem) const;

   int selectBestTarget(const AutopilotTelemetry &telem,
                        DropPointResult &outBestDP,
                        Coord &outPredictedTarget,
                        double hysteresisFactor = 0.10,
                        int ticksSinceLock = kMinLockTicks) const;

   // Snapshot of the last tick — for logging to simulation.json in main.cpp.
   // CAutopilot itself does not write to any files (I/O is handled by main.cpp);
   // it only exposes these data after each step().
   const AutopilotStepInfo& lastStepInfo() const { return m_lastStepInfo; }
private:
   std::unique_ptr<IBallisticSolver> m_solver;
   AmmoParams         m_ammo      {};
   float              m_hitRadius {0.0f};
   AutopilotLimits    m_limits {};
   std::vector<Target> m_targets;
   float m_lastTimeSec {0.0f};
   bool  m_hasLastTime  {false};
   float m_prevSpeedForPlateau {0.0f};
   int   m_plateauCount {0};
   float m_lockedHeadingRad {0.0f};
   Drone::CurrentState m_State {Drone::UNKNOWN};
   bool m_hasAmmo   {false};
   bool m_hasLimits {false};
   int  m_selectedTargetIndex {-1};
   AutopilotStepInfo m_lastStepInfo {};
   Coord m_prevPos{};
   bool m_hasPrevPos {false};
   float m_realAccumulatedDistance {0.0f};

   // Cooldown for target switching: during the first kMinLockTicks ticks after locking
   // a new m_selectedTargetIndex, other candidates are not even considered in
   // selectBestTarget(). A hard, predictable alternative/supplement to
   // percentage hysteresis.
   static constexpr int kMinLockTicks = 10; //i nitial approximation — 1 s at timeStep = 0.1
   int m_ticksSinceTargetLock {kMinLockTicks};

   // Additional constants and variables for implementing
   // an adaptive hysteresis mechanism -------------------------------------------
   static constexpr int    kObservePeriod  = 300;     // sliding window length (steps)
   static constexpr int    kObserveWarmup  = 50;      // require this many samples
                                                      //    before adapting; before that
                                                      //    use the neutral default below
   static constexpr double kHMin           = 0.10;    // hysteresis when "stuck"
   static constexpr double kHMax           = 0.25;    // hysteresis when productive
   static constexpr double kMovingFracLow  = 0.05;    // <= this -> H_MIN
   static constexpr double kMovingFracHigh = 0.30;    // >= this -> H_MAX
   std::array<int, kObservePeriod> m_movingWindow {};
   int m_movingFill = 0, m_movingSum = 0, m_movingHead = 0;
   //-----------------------------------------------------------------------------

   // Calculates the full drone travel time form the current position (assuming in the
   // STOPPED state) to the drop point described by dpr
   // returns -1.0 on any invalid input
   double calculateFullDroneTravelTime(const AutopilotTelemetry &telem,
                                       const DropPointResult &dpr) const;

   AutopilotDecision executeCurrentState(const AutopilotTelemetry &telem,
                                         double desiredHeadingRad,
                                         double headingDeadband);

   bool hasReachedDropPoint(const AutopilotTelemetry &telem, const DropPointResult &dp) const;

   double computeTimeToStop(const AutopilotTelemetry &telem) const;

   double updateHysteresisFactor();
};

#endif // AUTOPILOT_H