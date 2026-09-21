// Unit tests for CMissionProcessor.
//
// The processor depends only on the three interfaces, which makes it easy
// to drive with lightweight fakes -- no JSON files, no real solver maths.
#include "core/DronePhysics.h"
#include "core/MissionProcessor.h"
#include "dto/AmmoParams.h"
#include "dto/BallisticResult.h"
#include "dto/Coord.h"
#include "dto/MissionStep.h"
#include "interfaces/IBallisticSolver.h"
#include "interfaces/IConfigLoader.h"
#include "interfaces/ITargetProvider.h"
#include <gtest/gtest.h>
#include <memory>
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

TEST(MissionProcessor, StepsEngageTheOnlyTarget)
{
   FakeProvider  provider;
   provider.targets.push_back(makeTarget(30.0f, 10.0f));
   const FakeLoader fast;
   CDronePhysics physics;
   physics.initialize(fast.cfg, fast.cfg.startPos, fast.cfg.initialDir);

   auto  solverOwned = std::make_unique<FakeSolver>();
   auto* solver      = solverOwned.get();
   auto  loader      = std::make_unique<FakeLoader>();
   loader->cfg       = fast.cfg;
   CMissionProcessor mp(std::move(solverOwned), provider, physics,
                        std::move(loader));
   ASSERT_TRUE(mp.init());
   MissionStep last{};
   for (int k = 0; k < 3 && mp.hasNext(); ++k)
   {
      last = mp.step();
   }

   EXPECT_GT(solver->calls, 0);          // ballistics were consulted
   EXPECT_EQ(last.selectedTgtIdx, 0);    // the only target got selected
   EXPECT_FALSE(last.stateName.empty());
}

TEST(MissionProcessor, SelectsGeometricallyNearestTarget)
{
   FakeProvider  provider;
   provider.targets.push_back(makeTarget(20.0f, 0.0f)); // the point is further ahead, directly on course (no turn required)
   provider.targets.push_back(makeTarget(8.0f, 17.0f));  // the point is closer but requires a turn
   const FakeLoader fast;
   CDronePhysics physics;
   physics.initialize(fast.cfg, fast.cfg.startPos, fast.cfg.initialDir);
   auto  solverOwned = std::make_unique<FakeSolver>();
   auto  loader      = std::make_unique<FakeLoader>();
   loader->cfg        = fast.cfg;
   CMissionProcessor mp(std::move(solverOwned), provider, physics,
                        std::move(loader));
   ASSERT_TRUE(mp.init());
   MissionStep last{};
   for (int k=0; k<3 && mp.hasNext(); ++k)
   {
      last = mp.step();
   }
   EXPECT_EQ(last.selectedTgtIdx, 1); // the target, which is geometrically closer, not the one straight ahead.
}