#include "core/DronePhysics.h"
#include "dto/Coord.h"
#include "dto/DroneCommand.h"
#include "dto/DroneConfig.h"
#include "dto/DroneTelemetry.h"
#include <gtest/gtest.h>
#include <chrono>
#include <thread>

namespace
{
   // Wait for the telemetry condition until timeout. Returns true if the condition was met.
   template <typename Pred>
   bool waitFor(const CDronePhysics& ph, Pred pred,
                std::chrono::milliseconds timeout = std::chrono::milliseconds(500))
   {
      const auto deadline = std::chrono::steady_clock::now() + timeout;
      while (std::chrono::steady_clock::now() < deadline)
      {
         if (pred(ph.getTelemetry()))
         {
            return true;
         }
         std::this_thread::sleep_for(std::chrono::milliseconds(1));
      }
      return false;
   }

   DroneConfig makeConfig()
   {
      DroneConfig c{};
      c.attackSpeed     = 25.0f;
      c.accelPath       = 50.0f;
      c.angularSpeed    = 0.5f;
      c.simTimeStep     = 0.1f;   // planner tick == command-latch boundary
      c.physicsTimeStep = 0.01f;  // integration sub-step
      c.timeScale       = 100.0f; // 0.1 ms wall per sub-step: instant tests
      return c;
   }

   // CDronePhysics does not own its thread: run must be executed on a
   // caller-owned std::thread, released with start(), stopped with requestStop()
   // and JOINDE. This helper mirrors what main() does
   struct PhysicsRunner
   {
      explicit PhysicsRunner(CDronePhysics &ph)
         : m_ph(ph), m_th(&CDronePhysics::run, &ph)
      {
         while (!m_ph.isThreadReady())
         {
            std::this_thread::yield();
         }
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
} // anonymous namespace

TEST(CDronePhysics, NeverStartedDestructsCleanly)
{
   // No start(): destructor must not throw (joinable() guard) or hang.
   CDronePhysics ph(0.05);
   SUCCEED();
}

TEST(CDronePhysics, AcceleratingModeBuildsSpeedAndDistance)
{
   CDronePhysics ph;
   ph.initialize(makeConfig(), Coord{0.0f, 0.0f}, 0.0f);
   PhysicsRunner runner(ph);
   ph.sendCommand(DroneCommand{Drone::ACCELERATING, 0.0f});
   // The command latches at the next simTimeStep boundary, then speed and 
   // distance build up over sub-steps -- hence waitFor, not a instant check.
   // The mode stays ACCELERATING even after speed hits the attackSpeed cap:
   // the physics never switches modes by itself, that is the mission's call
   const bool moved = waitFor(ph, [](const DroneTelemetry &t){
      return t.mode == Drone::ACCELERATING && t.speed > 0.0f && t.accumDist > 0.0f;
   });
   ph.start();
   EXPECT_TRUE(moved);

   // The speed can reach the attackSpeed, but never exceed it
   EXPECT_TRUE(waitFor(ph, [](const DroneTelemetry &t){
      return t.speed >= 25.0f - 1e-3f;
   }));

   // check that speed does not exceed attackSpeed
   EXPECT_LE(ph.getTelemetry().speed, 25.0f + 1e-3f);
   EXPECT_EQ(ph.getTelemetry().mode, Drone::ACCELERATING);
}

TEST(CDronePhysics, TurningThenAcceleratingTransition)
{
   CDronePhysics ph(0.001);
   ph.initialize(makeConfig(), Coord{0.0f, 0.0f}, 0.0f);
   PhysicsRunner runner(ph);
   ph.sendCommand(DroneCommand{Drone::TURNING, 0.5f});   // +0.5 rad/s
   EXPECT_TRUE(waitFor(ph, [](const DroneTelemetry& t) {
      return t.mode == Drone::TURNING && t.direction > 0.01f;
   }));

   // Switch to ACCELERATING: enterMode should reset speed/accumDist to 0,
   // and leave direction as it was
   const float dirBefore = ph.getTelemetry().direction;
   ph.sendCommand(DroneCommand{Drone::ACCELERATING, 0.0f});
   EXPECT_TRUE(waitFor(ph, [](const DroneTelemetry& t) {
      return t.mode == Drone::ACCELERATING && t.accumDist > 0.0f;
   }));
   EXPECT_NEAR(ph.getTelemetry().direction, dirBefore, 0.05f); // direction didn't 'jumped'
   ph.requestStop();
}