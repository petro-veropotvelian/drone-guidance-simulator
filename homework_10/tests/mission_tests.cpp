// Unit tests for CMissionProcessor.
//
// The processor depends only on the three interfaces, which makes it easy
// to drive with lightweight fakes -- no JSON files, no real solver maths.
#include "core/DronePhysics.h"
#include "core/MissionProcessor.h"
#include "dto/AmmoParams.h"
#include "dto/BallisticResult.h"
#include "dto/Coord.h"
#include "interfaces/IBallisticSolver.h"
#include "interfaces/IConfigLoader.h"
#include "interfaces/ITargetProvider.h"
#include <gtest/gtest.h>
#include <memory>
#include <thread>
#include <vector>

namespace
{
   // --- fakes ----------------------------------------------------------
   class FakeSolver : public IBallisticSolver
   {
   public:
      int calls = 0;
      BallisticResult solve(float, float, const AmmoParams&) override
      {
         ++calls;
         BallisticResult r;
         r.status        = DropPointStatus::OK;
         r.ammoFlightTime = 1.0;
         r.horizDist      = 5.0;
         return r;
      }
   };

   class FakeProvider : public ITargetProvider
   {
   public:
      std::vector<Coord> coords;
      std::vector<Target> targets;
      int                 updateCalls = 0;

      void update(double) override { ++updateCalls; }
      int  getTargetCount()   const override { return static_cast<int>(targets.size()); }
      int  getTimeStepCount() const override { return 1; }
      Target getTarget(int i) const override
      {
         return targets.at(static_cast<std::size_t>(i));
      }
   };

   class FakeLoader : public IConfigLoader
   {
   public:
      DroneConfig cfg{};
      FakeLoader()
      {
         // Realistic, non-degenerate values - a zero-initialized DroneConfig
         // (all speeds/paths == 0) makes every travel-time calculation fail,
         // so no target could ever be selected and the mission would spin
         // until the step-count cap without ever finishing.
         cfg.startPos        = Coord{0.0f, 0.0f};
         cfg.altitude        = 100.0f;
         cfg.initialDir      = 0.0f;
         cfg.attackSpeed     = 10.0f;
         cfg.accelPath       = 5.0f;
         cfg.ammunition      = AmmoParams{0.35f, 0.07f, 0.0f};
         cfg.simTimeStep     = 0.1f;
         cfg.physicsTimeStep = 0.01f;
         cfg.timeScale       = 1.0f;
         cfg.targetTimeStep  = 0.05f;
         cfg.hitRadius       = 5.0f;
         cfg.angularSpeed    = 1.0f;
         cfg.turnThreshold   = 0.05f;
      }
      DroneConfig getConfig()   const override { return cfg; }
      double getArrayTimeStep() const override { return 1.0; }
   };

   Target makeTarget(float x, float y)
   {
      Target t;
      t.currCoord = Coord{x, y};
      return t;
   }
} // anonymous namespace

namespace
{
   // FakeLoader's timeScale is 1.0 (real-time); bump it so the sim-time-grid
   // wait inside step() takes ~10 ms wall per tick instead of 100 ms.
   FakeLoader makeFastLoader()
   {
      FakeLoader l;
      l.cfg.timeScale = 10.0f;
      return l;
   }

   struct PhysicsRunner
   {
      explicit PhysicsRunner(CDronePhysics& ph)
         : m_ph(ph), m_th(&CDronePhysics::run, &ph)
      {
         while (!m_ph.isThreadReady()) { std::this_thread::yield(); }
         m_ph.start();
      }
      ~PhysicsRunner()
      {
         m_ph.requestStop();
         m_th.join();
      }
      CDronePhysics& m_ph;
      std::thread    m_th;
   };
} // namespace

TEST(MissionProcessor, InitFailsOnNullSolver)
{
   FakeProvider provider;
   provider.targets.push_back((makeTarget(30.0f, 10.0f)));
   CDronePhysics physics;
   CMissionProcessor mp(nullptr, provider, physics, std::make_unique<FakeLoader>());
   EXPECT_FALSE(mp.init());
}

TEST(MissionProcessor, InitFailsOnNullLoader)
{
   FakeProvider provider;
   provider.targets.push_back((makeTarget(30.0f, 10.0f)));
   CDronePhysics physics;
   CMissionProcessor mp(std::make_unique<FakeSolver>(), provider, physics,
                        nullptr);
   EXPECT_FALSE(mp.init());
}


TEST(MissionProcessor, InitSucceedsAndSnapshotsInitialPose)
{
   FakeProvider  provider;
   provider.targets.push_back(makeTarget(30.0f, 10.0f));
   FakeLoader    proto;                       // just to read the config
   CDronePhysics physics;
   physics.initialize(proto.cfg, proto.cfg.startPos, proto.cfg.initialDir);

   CMissionProcessor mp(std::make_unique<FakeSolver>(), provider, physics,
                        std::make_unique<FakeLoader>());
   ASSERT_TRUE(mp.init());

   const MissionStep s0 = mp.snapshot();
   EXPECT_FLOAT_EQ(s0.dronePos.x, 0.0f);
   EXPECT_FLOAT_EQ(s0.dronePos.y, 0.0f);
   EXPECT_EQ(s0.stateName, "Stopped");
   EXPECT_EQ(s0.selectedTgtIdx, -1);
}

TEST(MissionProcessor, RunParksUntilStartAndStopsCleanly)
{
   FakeProvider  provider;
   provider.targets.push_back(makeTarget(30.0f, 10.0f));
   FakeLoader    proto;
   CDronePhysics physics;
   physics.initialize(proto.cfg, proto.cfg.startPos, proto.cfg.initialDir);
   CMissionProcessor mp(std::make_unique<FakeSolver>(), provider, physics,
                        std::make_unique<FakeLoader>());
   ASSERT_TRUE(mp.init());

   std::thread th(&CMissionProcessor::run, &mp);
   while (!mp.isThreadReady()) { std::this_thread::yield(); }
   mp.requestStop();                     // never start()ed: must unpark & exit
   th.join();
   EXPECT_TRUE(mp.takeSteps().empty());  // nothing was processed
}

TEST(MissionProcessor, StepsEngageTheOnlyTarget)
{
   FakeProvider  provider;
   provider.targets.push_back(makeTarget(30.0f, 10.0f));
   const FakeLoader fast = makeFastLoader();
   CDronePhysics physics;
   physics.initialize(fast.cfg, fast.cfg.startPos, fast.cfg.initialDir);

   auto  solverOwned = std::make_unique<FakeSolver>();
   auto* solver      = solverOwned.get();
   auto  loader      = std::make_unique<FakeLoader>();
   loader->cfg       = fast.cfg;
   CMissionProcessor mp(std::move(solverOwned), provider, physics,
                        std::move(loader));
   ASSERT_TRUE(mp.init());

   // The planner's sim-time-grid logging needs a LIVE physics thread.
   PhysicsRunner runner(physics);

   MissionStep last{};
   for (int k = 0; k < 3 && mp.hasNext(); ++k)
   {
      last = mp.step();
   }

   EXPECT_GT(solver->calls, 0);          // ballistics were consulted
   EXPECT_EQ(last.selectedTgtIdx, 0);    // the only target got selected
   EXPECT_FALSE(last.stateName.empty());
}

