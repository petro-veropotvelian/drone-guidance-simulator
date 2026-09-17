#ifndef MISSIONPROCESSOR_H
#define MISSIONPROCESSOR_H

#include "core/DronePhysics.h"
#include "dto/DroneContext.h"
#include "dto/DroneTelemetry.h"
#include "dto/MissionStep.h"
#include <atomic>
#include <condition_variable>
#include <memory>
#include <mutex>
#include <vector>

// Forward declarations
class IBallisticSolver;
class ITargetProvider;
class IConfigLoader;
class IDroneState;

// number of simulation steps
static constexpr int kMinSteps     = 5000;      // minimum
static constexpr int kMaxStepsCap  = 20000;     // maximum
static constexpr int kDefaultSteps = 10000;     // default

class CMissionProcessor
{
private:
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
   int m_movingWindow[kObservePeriod] = {};
   int m_movingFill = 0, m_movingSum = 0, m_movingHead = 0;
//-----------------------------------------------------------------------------
   std::unique_ptr<IBallisticSolver> sp_Solver;
   ITargetProvider*                  sp_TargetProvider;   // non-owning (owned by main)
   std::unique_ptr<IConfigLoader>    sp_ConfigLoader;
   int m_maxSteps {kDefaultSteps};
   int nTimeSteps {0};
   int m_stepIdx  {0}; // step counter
   bool m_missionDone {false};
   DroneContext   m_ctx;
   CDronePhysics& m_physics;                 // non-owning (owned by main)
   std::unique_ptr<IDroneState> m_state;

   // --- mission-thread coordination (the std::thread itself is owned by main) ---
   std::atomic<bool>        m_ready        {false}; // thread is up & parked
   std::atomic<bool>        m_stopRequested{false}; // asked to stop early
   bool                     m_started      {false}; // guarded by m_startMx
   std::mutex               m_startMx;
   std::condition_variable  m_startCv;
   std::vector<MissionStep> m_steps;                // accrued by the thread
   DroneCommand             m_prevCmd {Drone::STOPPED, 0.0f}; // governs the row being logged
   mutable std::mutex       m_stepsMutex;           // guards m_steps

   // Copies the kinematic snapshot out of m_physics into m_ctx so the
   // existing target-selection / drop-check code keeps reading from m_ctx
   // unchanged
   void syncTelemetry(const DroneTelemetry& telem);
public:
   CMissionProcessor(std::unique_ptr<IBallisticSolver> sp_S,
                     ITargetProvider&                  targets,
                     CDronePhysics&                    physics,
                     std::unique_ptr<IConfigLoader>    sp_CL);
   ~CMissionProcessor();

   bool init();
   // true while there are remaining time steps to process
   bool hasNext() const;
   MissionStep step();  // iterates targets within a time step, advances time step when all targets done
   MissionStep snapshot() const; // returns current state; doesn't modify anything
   void reset();

   // --- own-thread body & coordination (mission in its own thread) ---
   void run();                                  // thread entry: parks until start()
   void start();                                // release the parked thread
   bool isThreadReady() const { return m_ready.load(); }
   void requestStop();
   std::vector<MissionStep> takeSteps();        // move out accrued steps (after join)

   inline bool IsMissionDone() const { return m_missionDone; }

   void changeSolver(std::unique_ptr<IBallisticSolver> sp_BS);

};
#endif // MISSIONPROCESSOR_H