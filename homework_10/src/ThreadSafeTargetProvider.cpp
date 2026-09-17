#include "core/ThreadSafeTargetProvider.h"
#include "dto/Target.h"
#include <chrono>
#include <cstddef>
#include <mutex>
#include <thread>
#include <vector>


CThreadSafeTargetProvider::CThreadSafeTargetProvider(
                              std::unique_ptr<ITargetProvider> inner,
                              double targetTimeStep, double timeScale,
                              std::function<double()> simClock)
: m_inner(std::move(inner))
, m_clock(std::move(simClock))
, m_targetStep(targetTimeStep)
, m_period((timeScale > 0.0) ? targetTimeStep / timeScale : 0.0)
{
   // Publish the t == 0 snapshot up front so the planner can read initial
   // target positions during init(), before the thread advances anything.
   publishSnapshot(0.0);
}

void CThreadSafeTargetProvider::publishSnapshot(double simTime)
{
   std::vector<Target> fresh;
   {
      std::lock_guard<std::mutex> lk(m_innerMutex);
      m_inner->update(simTime);
      const int count = m_inner->getTargetCount();
      fresh.reserve(static_cast<std::size_t>(count));
      for (int i = 0; i < count; ++i)
      {
         fresh.push_back(m_inner->getTarget(i));
      }
   }
   std::lock_guard<std::mutex> lk(m_mutex);
   m_snapshot.swap(fresh);
   m_snapTime = simTime;                 // world time this snapshot is valid at
}

void CThreadSafeTargetProvider::run()
{
   using namespace std::chrono;
   const auto period = duration_cast<nanoseconds>(duration<double>(m_period));

   m_ready = true;                        // parked & ready; main may start()
   {
      std::unique_lock<std::mutex> lk(m_startMx);
      m_startCv.wait(lk, [this] { return m_started; });
   }

   auto next = steady_clock::now();      // absolute-deadline wall pacing

   while (m_running)
   {
      // Sample the WORLD clock (physics sim-time) when available: targets and
      // the drone then live on one time base, and no skew can accumulate
      // between two free-running wall-paced loops. Fallback: own sim-time
      // (unit tests construct the wrapper without a clock).
      const double simTime = m_clock ? m_clock() : (m_ownTime += m_targetStep);
      publishSnapshot(simTime);

      if (m_period > 0.0)
      {
         next += period;
         std::this_thread::sleep_until(next);
      }
   }
}

void CThreadSafeTargetProvider::start()
{
   {
      std::lock_guard<std::mutex> lk(m_startMx);
      m_started = true;
   }
   m_startCv.notify_all();
}

void CThreadSafeTargetProvider::requestStop()
{
   m_running = false;
   {
      std::lock_guard<std::mutex> lk(m_startMx);   // unblock a parked run()
      m_started = true;
   }
   m_startCv.notify_all();
}

int CThreadSafeTargetProvider::getTargetCount() const
{
   std::lock_guard<std::mutex> lock(m_mutex);
   return static_cast<int>(m_snapshot.size());
}

Target CThreadSafeTargetProvider::getTarget(int index) const
{
   Target t;
   double age = 0.0;
   {
      std::lock_guard<std::mutex> lock(m_mutex);
      t = m_snapshot.at(static_cast<std::size_t>(index));
      if (m_clock)
      {
         age = m_clock() - m_snapTime;   // how stale this snapshot is NOW
      }
   }
   if (age > 0.0)
   {
      t.measAge += static_cast<float>(age);   // predictTarget() compensates it
   }
   return t;
}

int CThreadSafeTargetProvider::getTimeStepCount() const
{
   std::lock_guard<std::mutex> lk(m_innerMutex);
   return m_inner->getTimeStepCount();
}