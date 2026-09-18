#include "core/Autopilot.h"
#include "core/AnalyticalSolver.h"
#include <gtest/gtest.h>
#include <memory>

namespace
{
   // Limits, close to mission 1 (checker --selftest): maxV=10 maxA=5 maxW=1.0
   constexpr AutopilotLimits kLimits{
      /*attackSpeed*/      10.0f,
      /*accelerationPath*/ 10.0f,
      /*angularSpeed*/     1.0f,
      /*turnThreshold*/    0.05f,
   };

   CAutopilot makeAutopilot()
   {
      CAutopilot ap(std::make_unique<CAnalyticalSolver>());
      ap.setLimits(kLimits);
      return ap;
   }
}

// The drone's course already exactly matches the desired one -- 
// turnRate should be ~0 (within turnThreshold), 
// otherwise the drone will twitch unnecessarily.
TEST(AutopilotHeadingControl, NoTurnWhenAlreadyOnHeading)
{
   CAutopilot ap = makeAutopilot();
   AutopilotTelemetry telem{Coord{100.0f, 100.0f}, 100.0f, 5.0f, 0.0f, 1.0f};

   AutopilotDecision d = ap.computeHeadingControl(telem, /*desiredHeadingRad=*/0.0);

  EXPECT_NEAR(d.turnRate, 0.0f, 0.05);
}


// Desired course is +90° (pi/2) relative to the current (0) -- the drone
// must definitely turn, and in the correct direction

TEST(AutopilotHeadingControl, TurnsTowardLargeHeadingError)
{
   CAutopilot ap = makeAutopilot();
   AutopilotTelemetry telem{Coord{100.0f, 100.0f}, 100.0f, 5.0f, 0.0f, 1.0f};

   AutopilotDecision d = ap.computeHeadingControl(telem, /*desiredHeadingRad=*/1.5708);

   EXPECT_NE(d.turnRate, 0.0f);
   EXPECT_GT(d.turnRate, 0.0f);
}

// turnRate must always remain within [-1, 1] regardless of 
// how large the angle error is (even if the error is pi).
TEST(AutopilotHeadingControl, TurnRateStaysNormalized)
{
   CAutopilot ap = makeAutopilot();
   AutopilotTelemetry telem{Coord{100.0f, 100.0f}, 100.0f, 5.0f, 0.0f, 1.0f};

   AutopilotDecision d = ap.computeHeadingControl(telem, /*desiredHeadingRad=*/3.14159);

   EXPECT_LE(std::abs(d.turnRate), 1.0f);
}

// Small angle error (less than turnThreshold) should not trigger a turn,
// otherwise the drone will constantly twitch around zero (dead-band).
TEST(AutopilotHeadingControl, NoDitherInsideDeadband)
{
   CAutopilot ap = makeAutopilot();
   AutopilotTelemetry telem{Coord{100.0f, 100.0f}, 100.0f, 5.0f, 0.0f, 1.0f};

   // error 0.01 rad < turnThreshold (0.05)
   AutopilotDecision d = ap.computeHeadingControl(telem, /*desiredHeadingRad=*/0.01);

   EXPECT_NEAR(d.turnRate, 0.0f, 0.01f);
}
