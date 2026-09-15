// Unit tests for CAnalyticalSolver.
// Golden numeric values were produced by running the solver itself and
// match the reference values used in the homework_06 ballistics tests.
#include "core/AnalyticalSolver.h"
#include "dto/AmmoParams.h"
#include "dto/Coord.h"
#include "dto/DropPointResult.h"
#include <gtest/gtest.h>

namespace
{
   // A reusable "known-good" ammunition (mass, drag, lift).
   constexpr AmmoParams kVog{0.35f, 0.07f, 0.0f};
}

// --- happy path: maneuver required -------------------------------------
TEST(AnalyticalSolver, BasicScenarioMatchesReference)
{
   CAnalyticalSolver solver;
   const DropPointResult r =
       solver.solve(Coord{180.0f, 180.0f}, Coord{200.0f, 200.0f},
                    /*altitude*/ 100.0f, /*accelPath*/ 10.0f,
                    /*attackSpeed*/ 10.0f, kVog);

   ASSERT_EQ(r.status, DropPointStatus::OK);
   EXPECT_TRUE(r.ok());
   EXPECT_NEAR(r.dropPoint.x, 173.759, 0.01);
   EXPECT_NEAR(r.dropPoint.y, 173.759, 0.01);
   ASSERT_TRUE(r.maneuverRequired);
   EXPECT_NEAR(r.intermediatePoint.x, 166.688, 0.01);
   EXPECT_NEAR(r.intermediatePoint.y, 166.688, 0.01);
   EXPECT_NEAR(r.ammoFlightTime, 5.74976, 0.001);
   EXPECT_NEAR(r.horizDist, 37.11022, 0.001);
}

// --- happy path: gliding ammo, no maneuver -----------------------------
TEST(AnalyticalSolver, GlidingScenarioNoManeuver)
{
   CAnalyticalSolver solver;
   const AmmoParams glide{0.45f, 0.10f, 1.0f};
   const DropPointResult r =
       solver.solve(Coord{0.0f, 0.0f}, Coord{300.0f, 300.0f},
                    100.0f, 50.0f, 20.0f, glide);

   ASSERT_EQ(r.status, DropPointStatus::OK);
   EXPECT_FALSE(r.maneuverRequired);
   EXPECT_NEAR(r.dropPoint.x, 242.711, 0.01);
   EXPECT_NEAR(r.dropPoint.y, 242.711, 0.01);
}

// --- degenerate geometry: drone directly above target ------------------
TEST(AnalyticalSolver, DroneDirectlyAboveTargetStillSolves)
{
   CAnalyticalSolver solver;
   const DropPointResult r =
       solver.solve(Coord{200.0f, 200.0f}, Coord{200.0f, 200.0f},
                    100.0f, 10.0f, 10.0f, kVog);

   ASSERT_EQ(r.status, DropPointStatus::OK);
   EXPECT_TRUE(r.maneuverRequired);
   // intermediate point is pushed back along -X by (horizDist + accelPath)
   EXPECT_NEAR(r.intermediatePoint.x, 152.890, 0.01);
   EXPECT_NEAR(r.intermediatePoint.y, 200.000, 0.01);
}

// --- input validation: every guarded branch rejects bad input ----------
TEST(AnalyticalSolver, RejectsNonPositiveAttackSpeed)
{
   CAnalyticalSolver solver;
   const auto r = solver.solve(Coord{}, Coord{100.0f, 100.0f},
                               100.0f, 10.0f, /*speed*/ -5.0f, kVog);
   EXPECT_EQ(r.status, DropPointStatus::ERR_INVALID_INPUT);
   EXPECT_FALSE(r.ok());
}

TEST(AnalyticalSolver, RejectsNonPositiveAltitude)
{
   CAnalyticalSolver solver;
   const auto r = solver.solve(Coord{}, Coord{100.0f, 100.0f},
                               /*altitude*/ -10.0f, 10.0f, 10.0f, kVog);
   EXPECT_EQ(r.status, DropPointStatus::ERR_INVALID_INPUT);
}

TEST(AnalyticalSolver, RejectsNonPositiveMass)
{
   CAnalyticalSolver solver;
   const AmmoParams badMass{0.0f, 0.07f, 0.0f};
   const auto r = solver.solve(Coord{}, Coord{100.0f, 100.0f},
                               100.0f, 10.0f, 10.0f, badMass);
   EXPECT_EQ(r.status, DropPointStatus::ERR_INVALID_INPUT);
}

TEST(AnalyticalSolver, RejectsNonPositiveDrag)
{
   CAnalyticalSolver solver;
   const AmmoParams badDrag{0.35f, 0.0f, 0.0f};
   const auto r = solver.solve(Coord{}, Coord{100.0f, 100.0f},
                               100.0f, 10.0f, 10.0f, badDrag);
   EXPECT_EQ(r.status, DropPointStatus::ERR_INVALID_INPUT);
}
