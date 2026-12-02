#include <gtest/gtest.h>

#include <limits>

#include "phantom_panda_teleop/rcm_recovery.hpp"

using phantom_panda_teleop::RcmRecoveryHysteresis;
using phantom_panda_teleop::RcmRecoveryTransition;

TEST(RcmRecovery, RequiresConsecutiveSettledSamplesBeforeCompleting)
{
  RcmRecoveryHysteresis recovery;
  recovery.setup(0.0010, 0.0005, 3U);

  EXPECT_EQ(recovery.update(0.0011), RcmRecoveryTransition::ENTERED);
  EXPECT_TRUE(recovery.active());

  EXPECT_EQ(recovery.update(0.0004), RcmRecoveryTransition::NONE);
  EXPECT_EQ(recovery.update(0.0006), RcmRecoveryTransition::NONE);
  EXPECT_EQ(recovery.insideExitSamples(), 0U);
  EXPECT_TRUE(recovery.active());

  EXPECT_EQ(recovery.update(0.0005), RcmRecoveryTransition::NONE);
  EXPECT_EQ(recovery.update(0.0004), RcmRecoveryTransition::NONE);
  EXPECT_EQ(recovery.update(0.0003), RcmRecoveryTransition::COMPLETED);
  EXPECT_FALSE(recovery.active());
}

TEST(RcmRecovery, ErrorBetweenThresholdsDoesNotChatter)
{
  RcmRecoveryHysteresis recovery;
  recovery.setup(0.0010, 0.0005, 2U);

  EXPECT_EQ(recovery.update(0.0012), RcmRecoveryTransition::ENTERED);
  for (int sample = 0; sample < 1000; ++sample) {
    const double error = sample % 2 == 0 ? 0.0007 : 0.0009;
    EXPECT_EQ(recovery.update(error), RcmRecoveryTransition::NONE);
    EXPECT_TRUE(recovery.active());
  }

  EXPECT_EQ(recovery.update(0.0004), RcmRecoveryTransition::NONE);
  EXPECT_EQ(recovery.update(0.0004), RcmRecoveryTransition::COMPLETED);
  EXPECT_EQ(recovery.update(0.0008), RcmRecoveryTransition::NONE);
  EXPECT_FALSE(recovery.active());
}

TEST(RcmRecovery, ResetPreservesRequestedModeAndClearsSettleHistory)
{
  RcmRecoveryHysteresis recovery;
  recovery.setup(0.0010, 0.0005, 2U);
  recovery.reset(true);

  EXPECT_EQ(recovery.update(0.0004), RcmRecoveryTransition::NONE);
  recovery.reset(true);
  EXPECT_EQ(recovery.update(0.0004), RcmRecoveryTransition::NONE);
  EXPECT_TRUE(recovery.active());
  EXPECT_EQ(recovery.update(0.0004), RcmRecoveryTransition::COMPLETED);
}

TEST(RcmRecovery, RejectsInvalidThresholds)
{
  RcmRecoveryHysteresis recovery;
  EXPECT_THROW(recovery.setup(0.0, 0.0, 1U), std::invalid_argument);
  EXPECT_THROW(recovery.setup(0.001, 0.001, 1U), std::invalid_argument);
  EXPECT_THROW(recovery.setup(0.001, 0.0005, 0U), std::invalid_argument);
  EXPECT_THROW(
    recovery.setup(std::numeric_limits<double>::quiet_NaN(), 0.0005, 1U),
    std::invalid_argument);
}
