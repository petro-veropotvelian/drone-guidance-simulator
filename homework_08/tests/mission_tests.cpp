// Unit tests for CMissionProcessor.
//
// The processor depends only on the three interfaces, which makes it easy
// to drive with lightweight fakes -- no JSON files, no real solver maths.
#include "core/MissionProcessor.h"
#include "interfaces/IBallisticSolver.h"
#include "interfaces/IConfigLoader.h"
#include "interfaces/ITargetProvider.h"
#include <gtest/gtest.h>
#include <vector>

namespace
{
   // --- fakes ----------------------------------------------------------
   class FakeSolver : public IBallisticSolver
   {
   public:
      int calls = 0;
      DropPointResult solve(const Coord&, const Coord& targetPos, float, float,
                            float, const AmmoParams&) override
      {
         ++calls;
         DropPointResult r;
         r.status    = DropPointStatus::OK;
         r.dropPoint = targetPos;   // trivial: drop exactly on the target
         return r;
      }
   };

   class FakeProvider : public ITargetProvider
   {
   public:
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
   FakeProvider provider;
   FakeLoader   loader;
   CMissionProcessor mp(nullptr, &provider, &loader);
   EXPECT_FALSE(mp.init());
}

TEST(MissionProcessor, InitFailsOnNullProvider)
{
   FakeSolver solver;
   FakeLoader loader;
   CMissionProcessor mp(&solver, nullptr, &loader);
   EXPECT_FALSE(mp.init());
}

TEST(MissionProcessor, InitFailsOnNullLoader)
{
   FakeSolver   solver;
   FakeProvider provider;
   CMissionProcessor mp(&solver, &provider, nullptr);
   EXPECT_FALSE(mp.init());
}

// --- init() success path -----------------------------------------------
TEST(MissionProcessor, InitSucceedsWithAllDependencies)
{
   FakeSolver   solver;
   FakeProvider provider;
   FakeLoader   loader;
   provider.targets.push_back(makeTarget(10.0f, 0.0f));

   CMissionProcessor mp(&solver, &provider, &loader);
   EXPECT_TRUE(mp.init());
}

// --- iteration drives the solver for each available target -------------
TEST(MissionProcessor, StepProducesSolutionPerTarget)
{
   FakeSolver   solver;
   FakeProvider provider;
   FakeLoader   loader;
   provider.targets.push_back(makeTarget(10.0f, 0.0f));
   provider.targets.push_back(makeTarget(20.0f, 5.0f));

   CMissionProcessor mp(&solver, &provider, &loader);
   ASSERT_TRUE(mp.init());

   int produced = 0;
   while (mp.hasNext())
   {
      const MissionStep s = mp.step();
      EXPECT_EQ(s.dropPt.status, DropPointStatus::OK);
      ++produced;
      ASSERT_LT(produced, 100);   // guard against a runaway loop
   }
   EXPECT_GT(produced, 0);
   EXPECT_EQ(solver.calls, produced);
}
