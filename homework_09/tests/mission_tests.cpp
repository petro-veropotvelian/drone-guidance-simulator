// Unit tests for CMissionProcessor.
//
// The processor depends only on the three interfaces, which makes it easy
// to drive with lightweight fakes -- no JSON files, no real solver maths.
#include "core/MissionProcessor.h"
#include "dto/AmmoParams.h"
#include "dto/BallisticResult.h"
#include "dto/Coord.h"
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
         cfg.startPos      = Coord{0.0f, 0.0f};
         cfg.altitude      = 100.0f;
         cfg.initialDir    = 0.0f;
         cfg.attackSpeed   = 10.0f;
         cfg.accelPath     = 5.0f;
         cfg.ammunition    = AmmoParams{0.35f, 0.07f, 0.0f};
         cfg.simTimeStep   = 0.1f;
         cfg.hitRadius     = 5.0f;
         cfg.angularSpeed  = 1.0f;
         cfg.turnThreshold = 0.05f;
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
}

// --- init() must reject any null dependency ----------------------------
TEST(MissionProcessor, InitFailsOnNullSolver)
{
   auto provider  = std::make_unique<FakeProvider>();
   auto loader    = std::make_unique<FakeLoader>();
   CMissionProcessor mp(nullptr, std::move(provider), std::move(loader));
   EXPECT_FALSE(mp.init());
}

TEST(MissionProcessor, InitFailsOnNullProvider)
{
   auto solver = std::make_unique<FakeSolver>();
   auto loader = std::make_unique<FakeLoader>();
   CMissionProcessor mp(std::move(solver), nullptr, std::move(loader));
   EXPECT_FALSE(mp.init());
}

TEST(MissionProcessor, InitFailsOnNullLoader)
{
   auto solver    = std::make_unique<FakeSolver>();
   auto provider  = std::make_unique<FakeProvider>();
   CMissionProcessor mp(std::move(solver), std::move(provider), nullptr);
   EXPECT_FALSE(mp.init());
}

// --- init() success path -----------------------------------------------
TEST(MissionProcessor, InitSucceedsWithAllDependencies)
{
   auto solver    = std::make_unique<FakeSolver>();
   auto provider  = std::make_unique<FakeProvider>();
   auto loader    = std::make_unique<FakeLoader>();
   provider->targets.push_back(makeTarget(10.0f, 0.0f));

   CMissionProcessor mp(std::move(solver), std::move(provider), std::move(loader));
   EXPECT_TRUE(mp.init());
}

// --- iteration drives the solver once per step, regardless of target
// count: ballistics (ammoFlightTime/horizDist) are the same for every
// target in a step, so selectBestTarget() solves for them once and reuses
// them - it no longer re-solves per target/per fixed-point iteration.
TEST(MissionProcessor, StepCallsSolverExactlyOncePerStep)
{
   auto solver    = std::make_unique<FakeSolver>();
   auto provider  = std::make_unique<FakeProvider>();
   auto loader    = std::make_unique<FakeLoader>();
   provider->targets.push_back(makeTarget(10.0f, 0.0f));
   provider->targets.push_back(makeTarget(20.0f, 5.0f));
   FakeSolver* solverObs = solver.get();                 // non-owning observer
   CMissionProcessor mp(std::move(solver), std::move(provider), std::move(loader));
   ASSERT_TRUE(mp.init());

   int produced = 0;
   while (mp.hasNext())
   {
      const MissionStep s = mp.step();
      EXPECT_EQ(s.dropPt.status, DropPointStatus::OK);
      ++produced;
      ASSERT_LT(produced, 200);   // guard against a runaway loop
   }
   EXPECT_GT(produced, 0);
   EXPECT_EQ(solverObs->calls, produced);
}
