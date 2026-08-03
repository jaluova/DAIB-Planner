#include <gtest/gtest.h>

#include <plan_manage/planning_safety_latch.h>

TEST(PlanningSafetyLatch, StartupWaitDoesNotLatchBeforeFirstValidInput)
{
  ego_planner::PlanningSafetyLatch latch;
  latch.observeInput(false);
  EXPECT_FALSE(latch.isLatched());
  EXPECT_FALSE(latch.isReady());
}

TEST(PlanningSafetyLatch, FaultPublishesOneStopAndCannotRecover)
{
  ego_planner::PlanningSafetyLatch latch;
  latch.observeInput(true);
  ASSERT_TRUE(latch.isReady());

  latch.observeInput(false);
  ASSERT_TRUE(latch.isLatched());
  EXPECT_TRUE(latch.claimEmergencyStopPublication());
  EXPECT_FALSE(latch.claimEmergencyStopPublication());

  latch.observeInput(true);
  EXPECT_TRUE(latch.isLatched());
  EXPECT_FALSE(latch.isReady());
  EXPECT_FALSE(latch.claimEmergencyStopPublication());
}

int main(int argc, char **argv)
{
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
