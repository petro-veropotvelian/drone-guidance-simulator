#include <gtest/gtest.h>
#include <cstdint>
#include <new>
#include "dto/Coord.h"
#include "common/AngleMath.h"
#include "mavlink/GeoRef.h"

TEST(GeoRefTest, TestCoordConversionToGlobal)
{
   Coord c{500.0f, 500.0f};
   GeoRef gr{};
   GeoPos gp = gr.toGlobal(c);
   EXPECT_EQ(gp.latE7, 504545916);
   EXPECT_EQ(gp.lonE7, 305304539);
}

TEST(GeoRefTest, TestDirectionToAngleConversions)
{
   float dir1 = 0.0f; /* EAST*/
   uint16_t hdg1 = headingToCompassCdeg(dir1);
   EXPECT_EQ(hdg1, 9000);
   float yaw1 = headingToYawRad(dir1);
   EXPECT_NEAR(yaw1, 1.5707f, 0.0005f);
   float dir2 = angle::kPi/2.0; /* NORTH */
   uint16_t hdg2 = headingToCompassCdeg(dir2);
   EXPECT_EQ(hdg2, 0);
   float yaw2 = headingToYawRad(dir2);
   EXPECT_NEAR(yaw2, 0.0f, 0.0001f);
   float dir3 = angle::kPi; /* WEST */
   uint16_t hdg3 = headingToCompassCdeg(dir3);
   EXPECT_EQ(hdg3, 27000);
   float yaw3 = headingToYawRad(dir3);
   EXPECT_NEAR(yaw3, -1.5707f, 0.0005f);
   float dir4 = 3.0 * angle::kPi / 2.0; /* SOUTH */
   uint16_t hdg4 = headingToCompassCdeg(dir4);
   EXPECT_EQ(hdg4, 18000);
   float yaw4 = headingToYawRad(dir4);
   EXPECT_NEAR(yaw4, 3.14159f, 0.0005f);
}

TEST (GeoRefTest, TestNegativeAngleAndEquivalenceByModulus)
{
   // direction -PI/2 should be equal to 3PI/2 
   float dir1 = -angle::kPi / 2.0;
   uint16_t hdg1 = headingToCompassCdeg(dir1);
   float yaw1 = headingToYawRad(dir1);
   float dir2 = 3.0 * angle::kPi / 2.0;
   uint16_t hdg2 = headingToCompassCdeg(dir2);
   float yaw2 = headingToYawRad(dir2);
   EXPECT_EQ(hdg1, hdg2);
   float diff = static_cast<float>(angle::normalizeAngle(
                                   static_cast<double>(yaw1) - static_cast<double>(yaw2))
                                   );
   EXPECT_NEAR(diff, 0.0f, 0.00005f);
   // direction 0 should be equal to 2PI
   float dir3 = 0.0f;
   uint16_t hdg3 = headingToCompassCdeg(dir3);
   float yaw3 = headingToYawRad(dir3);
   float dir4 = 2*angle::kPi;
   uint16_t hdg4 = headingToCompassCdeg(dir4);
   float yaw4 = headingToYawRad(dir4);
   EXPECT_EQ(hdg3, hdg4);
   EXPECT_NEAR(yaw3, yaw4, 0.00005f);
}

TEST (GeoRefTest, TestBoundaryResultForSmallAngle)
{
   float dir1 = -0.0000001f;
   uint16_t hdg1 = headingToCompassCdeg(dir1);
   EXPECT_EQ(hdg1, 9000);
   float dir2 = 2*angle::kPi - 0.0000001;
   uint16_t hdg2 = headingToCompassCdeg(dir2);
   EXPECT_EQ(hdg2, 9000);
}