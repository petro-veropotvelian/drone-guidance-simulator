// Unit tests for CThreadSafeTargetProvider
//
// Validate the thread wrapper in isolation: lifecycle (start/stop/join,
// idempotent stop, never-started destruction) and race-free snapshot access
// under concurrent readers.
#include "core/ThreadSafeTargetProvider.h"
#include "dto/Target.h"
#include "interfaces/ITargetProvider.h"
#include <gtest/gtest.h>
#include <atomic>
#include <chrono>
#include <functional>
#include <memory>
#include <thread>
#include <vector>

namespace
{
   // update(simTime) writes currCoord.x = simTime + i for each target.
   class FakeInner : public ITargetProvider
   {
   public:
      explicit FakeInner(int n) : m_n(n), m_current(static_cast<std::size_t>(n)) {}
      void update(double simTime) override
      {
         for (int i = 0; i < m_n; ++i)
         {
            m_current[static_cast<std::size_t>(i)].currCoord.x =
                static_cast<float>(simTime + i);
         }
      }
      int    getTargetCount()   const override { return m_n; }
      int    getTimeStepCount() const override { return 1000; }
      Target getTarget(int index) const override
      {
         return m_current.at(static_cast<std::size_t>(index));
      }
   private:
      int                 m_n;
      std::vector<Target> m_current;
   };

   // "Fake physics" for the provider is just a hand-cranked world clock: the
   // provider depends on std::function<double()>, not on CDronePhysics (the
   // whole point of the DIP-style decoupling), so a test can drive the
   // simulation time deterministically with one atomic double.
   struct FakeClock
   {
      std::atomic<double> t{0.0};
      std::function<double()> fn()
      {
         return [this] { return t.load(); };
      }
   };

   // CThreadSafeTargetProvider does not own its thread: run must be executed on a
   // caller-owned std::thread, released with start(), stopped with requestStop()
   // and JOINED. This helper mirrors what main() does
   struct ProviderRunner
   {
      explicit ProviderRunner(CThreadSafeTargetProvider &tpr)
         : m_tpr(tpr), m_th(&CThreadSafeTargetProvider::run, &tpr)
      {
         while (!m_tpr.isThreadReady())
         {
            std::this_thread::yield();
         }
         m_tpr.start();
      }

      ~ProviderRunner()
      {
         m_tpr.requestStop();
         m_th.join();
      }
      CThreadSafeTargetProvider& m_tpr;
      std::thread    m_th;
   };

   template <typename Pred>
   bool waitFor(Pred pred,
                std::chrono::milliseconds timeout = std::chrono::milliseconds(500))
   {
      const auto deadline = std::chrono::steady_clock::now() + timeout;
      while (std::chrono::steady_clock::now() < deadline)
      {
         if (pred()) { return true; }
         std::this_thread::sleep_for(std::chrono::milliseconds(1));
      }
      return false;
   }
} // anonymous namespace

TEST(ThreadSafeTargetProvider, DestructsCleanlyWithoutUpdate)
{
   // Thread starts in the ctor and parks on the barrier; the dtor must
   // notify + join, not hang.
   CThreadSafeTargetProvider p(std::make_unique<FakeInner>(2), 0.05, 10.0);
   SUCCEED();
}

TEST(ThreadSafeTargetProvider, ConstructorPublishesInitialShaphot)
{
   CThreadSafeTargetProvider p (std::make_unique<FakeInner>(3), 0.05, 10.0);
   EXPECT_EQ(p.getTargetCount(), 3);
   EXPECT_FLOAT_EQ(p.getTarget(0).currCoord.x, 0.0f);    // t == 0 : x == 0 + i
   EXPECT_FLOAT_EQ(p.getTarget(2).currCoord.x, 2.0f);
}

TEST(ThreadSafeTargetProvider, UpdateIsNoOp)
{
   CThreadSafeTargetProvider p(std::make_unique<FakeInner>(2), 0.05, 10.0);
   p.update(42.0);   // the planner's clock argument is ignored by design
   EXPECT_FLOAT_EQ(p.getTarget(1).currCoord.x, 1.0f);
}

TEST(ThreadSafeTargetProvider, MeasAgeTracksWorldClockWithoutAnyThread)
{
   // No provider thread at all: the ctor snapshot (taken at t == 0) simply
   // AGES as the world clock advances, and getTarget() must report that age
   // so predictTarget() can compensate for it.
   FakeClock clk;
   CThreadSafeTargetProvider p(std::make_unique<FakeInner>(1), 0.05, 10.0,
                               clk.fn());
   EXPECT_NEAR(p.getTarget(0).measAge, 0.0f, 1e-6f);

   clk.t = 2.5;   // hand-crank the world 2.5 sim-seconds forward
   EXPECT_NEAR(p.getTarget(0).measAge, 2.5f, 1e-4f);
   EXPECT_FLOAT_EQ(p.getTarget(0).currCoord.x, 0.0f);   // snapshot unchanged
}


TEST(ThreadSafeTargetProvider, ThreadFollowsWorldClock)
{
   FakeClock clk;
   CThreadSafeTargetProvider p(std::make_unique<FakeInner>(2), 0.05, 10.0,
                               clk.fn());
   ProviderRunner runner(p);

   clk.t = 7.0;   // jump the world clock; the provider must catch up
   EXPECT_TRUE(waitFor([&p] {
      return p.getTarget(0).currCoord.x > 6.9f;   // snapshot at ~t == 7
   }));
   // A fresh snapshot at the current clock: its age must be ~0 again.
   EXPECT_LT(p.getTarget(0).measAge, 0.2f);
}

TEST(ThreadSafeTargetProvider, OwnTimeFallbackWithoutClock)
{
   // No clock (unit-test / standalone mode): the provider free-runs on its
   // own sim-time, advancing targetTimeStep per wall period.
   CThreadSafeTargetProvider p(std::make_unique<FakeInner>(1), 0.05, 10.0);
   ProviderRunner runner(p);
   EXPECT_TRUE(waitFor([&p] { return p.getTarget(0).currCoord.x > 0.2f; }));
}

TEST(ThreadSafeTargetProvider, RequestStopBeforeStartJoinsCleanly)
{
   CThreadSafeTargetProvider p(std::make_unique<FakeInner>(1), 0.05, 10.0);
   std::thread th(&CThreadSafeTargetProvider::run, &p);
   while (!p.isThreadReady()) { std::this_thread::yield(); }
   p.requestStop();   // never start()ed: must unpark and exit
   th.join();
   SUCCEED();
}

TEST(ThreadSafeTargetProvider, ConcurrentReadersSeeConsistentSnapshot)
{
   FakeClock clk;
   CThreadSafeTargetProvider p(std::make_unique<FakeInner>(4), 0.05, 10.0,
                               clk.fn());
   ProviderRunner runner(p);

   std::atomic<bool> ok{true};
   auto reader = [&]
   {
      for (int k = 0; k < 2000; ++k)
      {
         if (p.getTargetCount() != 4) { ok = false; break; }
         const Target t = p.getTarget(k % 4);
         if (t.currCoord.x < static_cast<float>(k % 4)) { ok = false; break; }
         clk.t = clk.t.load() + 0.001;
      }
   };
   std::thread r1(reader), r2(reader);
   r1.join();
   r2.join();
   EXPECT_TRUE(ok.load());
}
