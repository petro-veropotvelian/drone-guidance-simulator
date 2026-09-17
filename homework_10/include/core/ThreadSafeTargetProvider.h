#ifndef THREADSAFETARGETPROVIDER_H
#define THREADSAFETARGETPROVIDER_H

#include "dto/Target.h"
#include "interfaces/ITargetProvider.h"
#include <atomic>
#include <condition_variable>
#include <functional>
#include <memory>
#include <mutex>
#include <vector>

// Self-paced thread wrapper around an inner ITargetProvider. Its
// thread advances the inner targets by targetTimeStep of sim-time every
// targetTimeStep/timeScale wall-seconds and republishes a snapshot under a
// mutex; the planner reads the snapshot without blocking. The std::thread
// itself is owned by main: main runs run() on a thread, waits isThreadReady(),
// releases it with start(), ends it with requestStop().
class CThreadSafeTargetProvider : public ITargetProvider
{
public:
   // simClock: the simulation WORLD CLOCK (physics sim-time). When provided,
   // every snapshot is taken AT that clock and stamped with it, and readers
   // get Target::measAge = clock_now - snapshot_time, so the planner's
   // prediction compensates the snapshot age exactly.
   // Without a clock the provider free-runs on its own sim-time.
   CThreadSafeTargetProvider(std::unique_ptr<ITargetProvider> inner,
                             double targetTimeStep, double timeScale,
                             std::function<double()> simClock = {});
   ~CThreadSafeTargetProvider() override = default;

   CThreadSafeTargetProvider(const CThreadSafeTargetProvider&)            = delete;
   CThreadSafeTargetProvider& operator=(const CThreadSafeTargetProvider&) = delete;
   CThreadSafeTargetProvider(CThreadSafeTargetProvider&&)                 = delete;
   CThreadSafeTargetProvider& operator=(CThreadSafeTargetProvider&&)      = delete;

   // --- thread body & coordination (std::thread owned by main) ---
   void run();                                   // parks until start(), then self-advances
   void start();                                 // release the parked loop
   bool isThreadReady() const { return m_ready.load(); }
   void requestStop();                           // end the loop

   // --- ITargetProvider: planner-facing, reads the published snapshot ---
   void   update(double /*simTime*/) override {} // self-paced: external clock ignored
   int    getTargetCount()           const override;
   Target getTarget(int index)       const override;
   int    getTimeStepCount()         const override;

private:
   void publishSnapshot(double simTime);         // advance inner, swap snapshot

   std::unique_ptr<ITargetProvider> m_inner;     // CJsonTargetProvider inside
   mutable std::mutex               m_innerMutex;// guards m_inner
   std::vector<Target>              m_snapshot;  // what the planner reads
   mutable std::mutex               m_mutex;     // guards m_snapshot

   std::function<double()> m_clock;              // world clock (physics sim-time)
   double m_snapTime   {0.0};                    // world time of m_snapshot (guarded by m_mutex)
   double m_ownTime    {0.0};                    // free-run clock when m_clock is empty
   double m_targetStep {0.0};                    // sim-seconds per tick
   double m_period     {0.0};                    // wall-seconds per tick

   std::atomic<bool>       m_running{true};
   std::atomic<bool>       m_ready  {false};
   bool                    m_started{false};     // guarded by m_startMx
   std::mutex              m_startMx;
   std::condition_variable m_startCv;
};
#endif // THREADSAFETARGETPROVIDER_H