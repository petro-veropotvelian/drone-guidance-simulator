// Unit tests for the JSON loaders.
//
// These tests follow the same temp-file approach used in the homework_06
// suite (write a small fixture, hand its path to the loader, remove it).
// A RAII helper keeps each test self-contained and leak-free on disk.
#include "core/JsonConfigLoader.h"
#include "core/JsonTargetProvider.h"
#include "dto/Coord.h"     // getTarget() returns Target by value; test reads t.currCoord.x
#include "dto/Target.h"
#include <gtest/gtest.h>
#include <cstdio>
#include <fstream>
#include <string>

namespace
{
   // Writes `content` to a uniquely named temp file and deletes it on scope
   // exit. Exposes the path via c_str() for the const char* loader APIs.
   class TempJson
   {
   public:
      explicit TempJson(std::string content)
         : m_path("test_" + std::to_string(s_counter++) + ".json")
      {
         std::ofstream f(m_path);
         f << content;
      }
      ~TempJson() { std::remove(m_path.c_str()); }

      TempJson(const TempJson&)            = delete;
      TempJson& operator=(const TempJson&) = delete;

      const char* c_str() const { return m_path.c_str(); }

   private:
      static inline int s_counter = 0;
      std::string       m_path;
   };

   const char* kValidAmmo = R"([
      {"name": "VOG-17", "mass": 0.35, "drag": 0.07, "lift": 0.0},
      {"name": "GLIDING", "mass": 0.45, "drag": 0.10, "lift": 1.0}
   ])";

   const char* kValidConfig = R"({
      "drone": {
         "position": {"x": 0.0, "y": 0.0},
         "altitude": 100.0,
         "initialDirection": 0.0,
         "attackSpeed": 10.0,
         "accelerationPath": 10.0,
         "angularSpeed": 1.0,
         "turnThreshold": 0.1
      },
      "ammo": "VOG-17",
      "simulation": {"timeStep": 0.1, "hitRadius": 5.0},
      "targetArrayTimeStep": 1.0
   })";
}

// ======================= CJsonConfigLoader =============================

TEST(JsonConfigLoader, LoadsValidConfigAndAmmo)
{
   TempJson ammo(kValidAmmo);
   TempJson cfg(kValidConfig);

   CJsonConfigLoader loader(cfg.c_str(), ammo.c_str());
   ASSERT_TRUE(loader.isValid());

   const DroneConfig c = loader.getConfig();
   EXPECT_FLOAT_EQ(c.altitude, 100.0f);
   EXPECT_FLOAT_EQ(c.attackSpeed, 10.0f);
   EXPECT_FLOAT_EQ(c.ammunition.mass, 0.35f);   // resolved from ammo table
   EXPECT_FLOAT_EQ(c.ammunition.drag, 0.07f);
   EXPECT_DOUBLE_EQ(loader.getArrayTimeStep(), 1.0);
}

TEST(JsonConfigLoader, RejectsMissingAmmoFile)
{
   TempJson cfg(kValidConfig);
   CJsonConfigLoader loader(cfg.c_str(), "no_such_ammo.json");
   EXPECT_FALSE(loader.isValid());
}

TEST(JsonConfigLoader, RejectsAmmoReferenceNotInTable)
{
   TempJson ammo(kValidAmmo);
   TempJson cfg(R"({"drone": {"altitude": 100.0, "attackSpeed": 10.0},
                    "ammo": "DOES-NOT-EXIST", "targetArrayTimeStep": 1.0})");
   CJsonConfigLoader loader(cfg.c_str(), ammo.c_str());
   EXPECT_FALSE(loader.isValid());
}

TEST(JsonConfigLoader, RejectsEmptyAmmoArray)
{
   TempJson ammo("[]");
   TempJson cfg(kValidConfig);
   CJsonConfigLoader loader(cfg.c_str(), ammo.c_str());
   EXPECT_FALSE(loader.isValid());
}

TEST(JsonConfigLoader, RejectsNonArrayAmmoTopLevel)
{
   TempJson ammo(R"({"name": "VOG-17"})");  // object, not array
   TempJson cfg(kValidConfig);
   CJsonConfigLoader loader(cfg.c_str(), ammo.c_str());
   EXPECT_FALSE(loader.isValid());
}

TEST(JsonConfigLoader, RejectsNonPositiveArrayTimeStep)
{
   TempJson ammo(kValidAmmo);
   TempJson cfg(R"({"drone": {"altitude": 100.0, "attackSpeed": 10.0},
                    "ammo": "VOG-17", "targetArrayTimeStep": 0.0})");
   CJsonConfigLoader loader(cfg.c_str(), ammo.c_str());
   EXPECT_FALSE(loader.isValid());
}

TEST(JsonConfigLoader, RejectsMalformedJson)
{
   TempJson ammo(R"([{"name": "VOG-17", "mass": )");  // truncated
   TempJson cfg(kValidConfig);
   CJsonConfigLoader loader(cfg.c_str(), ammo.c_str());
   EXPECT_FALSE(loader.isValid());
}

// ======================= CJsonTargetProvider ===========================

namespace
{
   const char* kValidTargets = R"({
      "targetCount": 1,
      "timeSteps": 3,
      "targets": [
         {"positions": [
            {"x": 0.0,  "y": 0.0},
            {"x": 10.0, "y": 0.0},
            {"x": 20.0, "y": 0.0}
         ]}
      ]
   })";
}

TEST(JsonTargetProvider, LoadsValidTrajectory)
{
   TempJson targets(kValidTargets);
   CJsonTargetProvider provider(targets.c_str(), /*arrayTimeStep*/ 1.0);
   ASSERT_TRUE(provider.isValid());
   EXPECT_EQ(provider.getTargetCount(), 1);
   EXPECT_EQ(provider.getTimeStepCount(), 3);
}

TEST(JsonTargetProvider, UpdateComputesSpeedAndDirection)
{
   TempJson targets(kValidTargets);
   CJsonTargetProvider provider(targets.c_str(), /*arrayTimeStep*/ 1.0);
   ASSERT_TRUE(provider.isValid());

   provider.update(0.0);            // sets index 0
   provider.update(1.0);            // advances to index 1: moved +10 in x over 1 s
   const Target t = provider.getTarget(0);
   EXPECT_TRUE(t.hasMotion);
   EXPECT_NEAR(t.speed, 10.0f, 1e-4f);
   EXPECT_NEAR(t.direction, 0.0f, 1e-4f);   // motion along +X
   EXPECT_NEAR(t.currCoord.x, 10.0f, 1e-4f);
}

TEST(JsonTargetProvider, RejectsMissingFile)
{
   CJsonTargetProvider provider("no_such_targets.json", 1.0);
   EXPECT_FALSE(provider.isValid());
}

TEST(JsonTargetProvider, RejectsTargetsNotAnArray)
{
   TempJson targets(R"({"targetCount": 1, "timeSteps": 1, "targets": {}})");
   CJsonTargetProvider provider(targets.c_str(), 1.0);
   EXPECT_FALSE(provider.isValid());
}

TEST(JsonTargetProvider, RejectsCountMismatch)
{
   // targetCount declares 2 but only 1 target is present
   TempJson targets(R"({
      "targetCount": 2, "timeSteps": 1,
      "targets": [ {"positions": [ {"x": 0.0, "y": 0.0} ]} ]
   })");
   CJsonTargetProvider provider(targets.c_str(), 1.0);
   EXPECT_FALSE(provider.isValid());
}

TEST(JsonTargetProvider, RejectsTimeStepMismatch)
{
   // timeSteps declares 3 but the target only has 1 position
   TempJson targets(R"({
      "targetCount": 1, "timeSteps": 3,
      "targets": [ {"positions": [ {"x": 0.0, "y": 0.0} ]} ]
   })");
   CJsonTargetProvider provider(targets.c_str(), 1.0);
   EXPECT_FALSE(provider.isValid());
}
