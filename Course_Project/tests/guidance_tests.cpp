// Unit tests for the verifying the operation of helper functions
// designed to control a drone (determining movement direction, 
// whether a turn is necessary, etc.).
#include "core/Guidance.h"
#include "dto/Coord.h"
#include "dto/Target.h"
#include <gtest/gtest.h>
#include <vector>

TEST(BuildStandoffPoint, ReturnsFalseWithoutEstablishedMotion)
{
   Target tg{};              // hasMotion == false  by default
   Coord out{};
   EXPECT_FALSE(buildStandoffPoint(tg, 100.0f, out));
}


TEST(BuildStandoffPoint, BehindTargetAlongPositiveX)
{
   Target tg{};
   tg.hasMotion = true;
   tg.currCoord = Coord{500.0f, 300.0f};
   tg.direction = 0.0f;      // moves along 0X axis
   Coord out{};
   ASSERT_TRUE(buildStandoffPoint(tg, 100.0f, out));
   EXPECT_NEAR(out.x, 400.0f, 1e-4f);
   EXPECT_NEAR(out.y, 300.0f, 1e-4f);
}


TEST(BuildStandoffPoint, BehindTargetAlongTargetDirection)
{
   Target tg{};
   tg.hasMotion = true;
   tg.currCoord = Coord{100.0f, 100.0f};
   tg.direction = 0.7854f;      // moves at an angle of 45 degrees
   Coord out{};
   ASSERT_TRUE(buildStandoffPoint(tg, 100.0f, out));
   EXPECT_NEAR(out.x, 29.2894f, 1e-4f);
   EXPECT_NEAR(out.y, 29.2892f, 1e-4f);
}

TEST (BuildStandoffPoint, EqualsTargetCoordWhenStandoffDistanceZero)
{
   Target tg{};
   tg.hasMotion = true;
   tg.currCoord = Coord{100.0f, 100.0f};
   tg.direction = 0.7854f;      // moves at an angle of 45 degrees
   Coord out{};
   ASSERT_TRUE(buildStandoffPoint(tg, 0.0f, out));
   ASSERT_EQ(tg.currCoord, out);
}

TEST(QuadraticRegressionPredict, PredictsStraightLineTrajectory)
{
   std::vector<Coord> v_coords;
   v_coords.push_back(Coord{0.0f, 0.0f});
   v_coords.push_back(Coord{3.536f, 3.536f});
   v_coords.push_back(Coord{7.071f, 7.071f});
   v_coords.push_back(Coord{10.607f, 10.607f});
   v_coords.push_back(Coord{14.142f, 14.142f});
   Coord benchmark {21.213f, 21.213f,};  // the calculated coordinate after 6 seconds
   Coord predicted{};
   double dt = 1.0;
   double horizon = 2.0;
   ASSERT_TRUE(quadraticRegressionPredict(v_coords, dt, horizon, predicted));
   EXPECT_NEAR(benchmark.x, predicted.x, 1e-3f);
   EXPECT_NEAR(benchmark.y, predicted.y, 1e-3f);
}

TEST(QuadraticRegressionPredict, PredictsParabolicTrajectory)
{
   std::vector<Coord> v_coords;
   v_coords.push_back(Coord{0.0f, 0.0f});
   v_coords.push_back(Coord{10.0f, 1.25f});
   v_coords.push_back(Coord{20.0f, 5.0f});
   v_coords.push_back(Coord{30.0f, 11.25f});
   v_coords.push_back(Coord{40.0f, 20.0f});
   v_coords.push_back(Coord{50.0f,31.25f});
   v_coords.push_back(Coord{60.0f, 45.0f});
   Coord benchmark {90.0f, 101.25f}; // the calculated coordinate after 9 seconds
   Coord predicted{};
   double dt = 1.0;
   double horizon = 3.0;
   ASSERT_TRUE(quadraticRegressionPredict(v_coords, dt, horizon, predicted));
   EXPECT_NEAR(benchmark.x, predicted.x, 1e-3f);
   EXPECT_NEAR(benchmark.y, predicted.y, 1e-3f);
}

TEST(QuadraticRegressionPredict, PredictsParabolicTrajectoryWithNoise0_1InInputData)
{
   // noise koefficient 0.1
   Coord benchmark {90.0f, 101.25f}; // the calculated coordinate after 9 seconds
   std::vector<Coord> v_coords_1;
   v_coords_1.push_back(Coord{-0.072f, -0.015f});
   v_coords_1.push_back(Coord{10.082f, 1.157f});
   v_coords_1.push_back(Coord{19.97f, 4.907f});
   v_coords_1.push_back(Coord{29.913f, 11.258f});
   v_coords_1.push_back(Coord{40.039f, 20.053f});
   v_coords_1.push_back(Coord{49.927f,31.223f});
   v_coords_1.push_back(Coord{60.041f, 44.924f});
   Coord predicted{};
   double dt = 1.0;
   double horizon = 3.0;
   ASSERT_TRUE(quadraticRegressionPredict(v_coords_1, dt, horizon, predicted));
   EXPECT_NEAR(benchmark.x, predicted.x, 0.25f);
   EXPECT_NEAR(benchmark.y, predicted.y, 0.25f);
}
TEST(QuadraticRegressionPredict, PredictsParabolicTrajectoryWithNoise0_2InInputData)
{
   // noise koefficient 0.2
   Coord benchmark {90.0f, 101.25f}; // the calculated coordinate after 9 seconds
   std::vector<Coord> v_coords_2;
   v_coords_2.push_back(Coord{0.051f, 0.171f});
   v_coords_2.push_back(Coord{10.152f, 1.389f});
   v_coords_2.push_back(Coord{19.837f, 5.045f});
   v_coords_2.push_back(Coord{29.865f, 11.299f});
   v_coords_2.push_back(Coord{39.966f, 20.11f});
   v_coords_2.push_back(Coord{50.156f,31.416f});
   v_coords_2.push_back(Coord{60.112f, 45.17f});
   Coord predicted{};
   double dt = 1.0;
   double horizon = 3.0;
   ASSERT_TRUE(quadraticRegressionPredict(v_coords_2, dt, horizon, predicted));
   EXPECT_NEAR(benchmark.x, predicted.x, 1.1f);
   EXPECT_NEAR(benchmark.y, predicted.y, 1.1f);
}