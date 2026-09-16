// Unit tests for CAnalyticalSolver (pure ammunition ballistics) and for
// buildDropPoint() (drone-route geometry).
//
// The two used to be exercised together through the old solver.solve()
// call, which mixed munition ballistics with drone-route planning. They
// are now separate responsibilities (see IBallisticSolver / DropGeometry),
// so they get separate test groups.

#include "common/AngleMath.h"
#include "core/AnalyticalSolver.h"
#include "core/DropGeometry.h"
#include "core/Guidance.h"
#include "dto/AmmoParams.h"
#include "dto/BallisticResult.h"
#include "dto/Coord.h"
#include "dto/DropPointResult.h"
#include <gtest/gtest.h>

namespace
{
   // A reusable "known-good" ammunition (mass, drag, lift).
   constexpr AmmoParams kVog{0.35f, 0.07f, 0.0f};
}

// ======================= CAnalyticalSolver (ballistics only) ===========
// solve() now takes only altitude/attackSpeed/ammo - no drone or target
// position, no accelPath - since those don't affect the munition's flight.

TEST(AnalyticalSolver, BasicScenarioMatchesReference)
{
   CAnalyticalSolver solver;
   const BallisticResult r = solver.solve(/*altitude*/ 100.0f, /*attackSpeed*/ 10.0f, kVog);

   ASSERT_EQ(r.status, DropPointStatus::OK);
   EXPECT_TRUE(r.ok());
   EXPECT_NEAR(r.ammoFlightTime, 5.74976, 0.001);
   EXPECT_NEAR(r.horizDist, 37.11022, 0.001);
}

TEST(AnalyticalSolver, GlidingScenarioResult)
{
   CAnalyticalSolver solver;
   const AmmoParams glide{0.45f, 0.10f, 1.0f};
   const BallisticResult r = solver.solve(100.0f, 20.0f, glide);

   ASSERT_EQ(r.status, DropPointStatus::OK);
   EXPECT_NEAR(r.ammoFlightTime, 6.368638, 0.001);
   EXPECT_NEAR(r.horizDist, 81.019217, 0.001);
}

TEST(AnalyticalSolver, RejectsNonPositiveAttackSpeed)
{
   CAnalyticalSolver solver;
   const auto r = solver.solve(100.0f, /*speed*/ -5.0f, kVog);
   EXPECT_EQ(r.status, DropPointStatus::ERR_INVALID_INPUT);
   EXPECT_FALSE(r.ok());
}

TEST(AnalyticalSolver, RejectsNonPositiveAltitude)
{
   CAnalyticalSolver solver;
   const auto r = solver.solve(/*altitude*/ -10.0f, 10.0f, kVog);
   EXPECT_EQ(r.status, DropPointStatus::ERR_INVALID_INPUT);
}

TEST(AnalyticalSolver, RejectsNonPositiveMass)
{
   CAnalyticalSolver solver;
   const AmmoParams badMass{0.0f, 0.07f, 0.0f};
   const auto r = solver.solve(100.0f, 10.0f, badMass);
   EXPECT_EQ(r.status, DropPointStatus::ERR_INVALID_INPUT);
}

TEST(AnalyticalSolver, RejectsNonPositiveDrag)
{
   CAnalyticalSolver solver;
   const AmmoParams badDrag{0.35f, 0.0f, 0.0f};
   const auto r = solver.solve(100.0f, 10.0f, badDrag);
   EXPECT_EQ(r.status, DropPointStatus::ERR_INVALID_INPUT);
}


// ======================= buildDropPoint (drone-route geometry) =========
// Geometry is now independent of the solver: it only needs the ballistic
// quantities (horizDist, flightTime) plus the drone/target positions and
// the acceleration-path length. The values below are exactly the
// horizDist/flightTime produced by BasicScenarioMatchesReference and
// GlidingScenarioResult above.

TEST(DropGeometry, ManeuverRequiredMatchesReference)
{
   const DropPointResult r = buildDropPoint(/*horizDist*/ 37.11022, /*flightTime*/ 5.74976,
                                            Coord{180.0f, 180.0f}, Coord{200.0f, 200.0f},
                                            /*accelPath*/ 10.0f);

   ASSERT_EQ(r.status, DropPointStatus::OK);
   EXPECT_TRUE(r.ok());
   ASSERT_TRUE(r.maneuverRequired);
   EXPECT_NEAR(r.dropPoint.x, 173.759, 0.01);
   EXPECT_NEAR(r.dropPoint.y, 173.759, 0.01);
   EXPECT_NEAR(r.intermediatePoint.x, 166.688, 0.01);
   EXPECT_NEAR(r.intermediatePoint.y, 166.688, 0.01);
}

TEST(DropGeometry, GlidingScenarioNoManeuver)
{
   const DropPointResult r = buildDropPoint(81.019217, 6.368638,
                                            Coord{0.0f, 0.0f}, Coord{300.0f, 300.0f},
                                            /*accelPath*/ 50.0f);

   ASSERT_EQ(r.status, DropPointStatus::OK);
   EXPECT_FALSE(r.maneuverRequired);
   EXPECT_NEAR(r.dropPoint.x, 242.711, 0.01);
   EXPECT_NEAR(r.dropPoint.y, 242.711, 0.01);
}

TEST(DropGeometry, DroneDirectlyAboveTargetStillSolves)
{
   const DropPointResult r = buildDropPoint(37.11022, 5.74976,
                                            Coord{200.0f, 200.0f}, Coord{200.0f, 200.0f},
                                            /*accelPath*/ 10.0f);

   ASSERT_EQ(r.status, DropPointStatus::OK);
   EXPECT_TRUE(r.maneuverRequired);
   // intermediate point is pushed back along -X by (horizDist + accelPath)
   EXPECT_NEAR(r.intermediatePoint.x, 152.890, 0.01);
   EXPECT_NEAR(r.intermediatePoint.y, 200.000, 0.01);
}

TEST(DropGeometry, RejectsNonPositiveHorizDist)
{
   const DropPointResult r = buildDropPoint(/*horizDist*/ 0.0, 5.0,
                                            Coord{}, Coord{100.0f, 100.0f}, 10.0f);
   EXPECT_EQ(r.status, DropPointStatus::ERR_NONPOSITIVE_HORIZ_DIST);
   EXPECT_FALSE(r.ok());
}

// ======================= Guidance helpers (unchanged) ===================

TEST(CheckTurnIsNeeded, BelowThresholdNoTurn)
{
   double diff{0.0};
   // course 0, target slightly to the side (0.05 rad), threshold 0.1 -> no turn needed
   EXPECT_FALSE(checkTurnIsNeeded(0.0f, 0.05, 0.1f, diff));
}

TEST(CheckTurnIsNeeded, AboveThresholdTurnsRight)
{
   double diff{0.0};
   EXPECT_TRUE(checkTurnIsNeeded(0.0f, 1.0, 0.1f, diff));
   EXPECT_NEAR(diff, 1.0, 1e-4);   // sign: target is to the left -> positive diff
}

TEST(CheckTurnIsNeeded, WrapAroundShortestArc)
{
   double diff{0.0};
   // course slightly less than +PI, target slightly beyond -PI - the shortest arc is small and negative
   checkTurnIsNeeded(3.1f, -3.1, 0.1f, diff);
   EXPECT_LT(std::fabs(diff), 0.2);         // не ~6.2, а коротка дуга через ±π
}

TEST(GetAngleToTarget, TargetDiagonally)
{
   double dAngle{0.0};
   const bool res = getAngleToTarget(Coord{}, Coord{100.0f, 100.0f}, dAngle);
   EXPECT_TRUE(res);
   EXPECT_NEAR(dAngle, angle::kPi / 4.0, 1e-4);   // 45 dergrees == PI/4 rad ~ 0.7854
}

TEST(GetAngleToTarget, TargetBelowGivesNegativeHalfPi)
{
   double dAngle{0.0};
   const bool res = getAngleToTarget(Coord{0.0f, 100.0f}, Coord{0.0f, -100.0f}, dAngle);
   EXPECT_TRUE(res);
   EXPECT_NEAR(dAngle, -angle::kPi/2.0, 1e-4);   // -90 dergrees == -PI/2 rad ~ -1.570796
}

TEST(GetAngleToTarget, AsymmetricCatchesAxisSwap)
{
   double dAngle{0.0};
   getAngleToTarget(Coord{}, Coord{100.0f, 50.0f}, dAngle);
   EXPECT_NEAR(dAngle, std::atan2(50.0, 100.0), 1e-4);  // ~0.4636, not 45 degrees
}
