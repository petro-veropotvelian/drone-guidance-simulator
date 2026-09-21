#include "core/DronePhysics.h"
#include "dto/Coord.h"
#include "dto/DroneCommand.h"
#include "dto/DroneConfig.h"
#include "dto/DroneTelemetry.h"
#include <gtest/gtest.h>

namespace
{
   DroneConfig makeConfig()
   {
      DroneConfig c{};
      c.attackSpeed     = 25.0f;
      c.accelPath       = 50.0f;
      c.angularSpeed    = 0.5f;
      c.simTimeStep     = 0.1f;   // planner tick
      c.physicsTimeStep = 0.01f;  // integration sub-step
      return c;
   }
} // anonymous namespace

TEST(CDronePhysics, InitializePublishesInitialPose)
{
   CDronePhysics ph;
   ph.initialize(makeConfig(), Coord{1.0f, 2.0f}, 0.3f);
   const DroneTelemetry t = ph.getTelemetry();
   EXPECT_EQ(t.mode, Drone::STOPPED);
   EXPECT_FLOAT_EQ(t.pos.x, 1.0f);
   EXPECT_FLOAT_EQ(t.pos.y, 2.0f);
   EXPECT_FLOAT_EQ(t.direction, 0.3f);
   EXPECT_FLOAT_EQ(t.speed, 0.0f);
}

TEST(CDronePhysics, AcceleratingModeBuildsSpeedAndDistance)
{
   CDronePhysics ph;
   ph.initialize(makeConfig(), Coord{0.0f, 0.0f}, 0.0f);

   DroneTelemetry t = ph.advanceOneTick(DroneCommand{Drone::ACCELERATING, 0.0f});
   EXPECT_EQ(t.mode, Drone::ACCELERATING);
   EXPECT_GT(t.speed, 0.0f);
   EXPECT_GT(t.accumDist, 0.0f);

   // Keep accelerating until the attackSpeed cap is reached (or a generous
   // tick budget runs out, in which case the assertion below will fail).
   for (int i = 0; i < 100 && t.speed < 25.0f - 1e-3f; ++i)
   {
      t = ph.advanceOneTick(DroneCommand{Drone::ACCELERATING, 0.0f});
   }
   EXPECT_NEAR(t.speed, 25.0f, 1e-3f);
   EXPECT_LE(t.speed, 25.0f + 1e-3f);       // never exceeds attackSpeed
   EXPECT_EQ(t.mode, Drone::ACCELERATING);  // physics never switches modes itself
}

TEST(CDronePhysics, TurningThenAcceleratingTransition)
{
   CDronePhysics ph;
   ph.initialize(makeConfig(), Coord{0.0f, 0.0f}, 0.0f);

   DroneTelemetry t = ph.advanceOneTick(DroneCommand{Drone::TURNING, 0.5f});
   EXPECT_EQ(t.mode, Drone::TURNING);
   EXPECT_GT(t.direction, 0.01f);

   // Switch to ACCELERATING: enterMode should reset speed/accumDist to 0,
   // and leave direction as it was.
   const float dirBefore = t.direction;
   t = ph.advanceOneTick(DroneCommand{Drone::ACCELERATING, 0.0f});
   EXPECT_EQ(t.mode, Drone::ACCELERATING);
   EXPECT_GT(t.accumDist, 0.0f);
   EXPECT_NEAR(t.direction, dirBefore, 0.05f);  // direction didn't 'jump'
}