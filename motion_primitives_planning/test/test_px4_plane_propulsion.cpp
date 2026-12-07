#include "../src/px4_propeller_thrust.h"

#include <gtest/gtest.h>

TEST(Px4PlanePropulsion, ProducesCalibratedThrustAtHighAirspeed)
{
  const Px4PropellerThrust thrust{6.0e-6, 0.2992};
  ASSERT_TRUE(thrust.valid());
  EXPECT_NEAR(thrust.force(2100, 71.76), 7.43, 0.15);
  EXPECT_GT(thrust.force(2100, 70), 0.0);
  EXPECT_DOUBLE_EQ(thrust.force(2100, 101), 0.0);
}

TEST(Px4PlanePropulsion, AdvanceSpeedChangesWithRotorSpeed)
{
  const Px4PropellerThrust thrust{6.0e-6, 0.2992};
  EXPECT_DOUBLE_EQ(thrust.force(0, 0), 0.0);
  EXPECT_DOUBLE_EQ(thrust.force(1000, 70), 0.0);
  EXPECT_GT(thrust.force(2500, 70), thrust.force(2100, 70));
  EXPECT_DOUBLE_EQ(thrust.force(2100, -10), thrust.force(2100, 0));
}

int main(int argc, char **argv)
{
  ::testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
