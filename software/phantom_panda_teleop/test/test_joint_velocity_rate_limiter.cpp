#include <gtest/gtest.h>

#include <array>
#include <cmath>
#include <limits>
#include <random>

#include "phantom_panda_teleop/joint_velocity_rate_limiter.hpp"

namespace
{

using Limiter = phantom_panda_teleop::JointVelocityRateLimiter;
using JointArray = std::array<double, Limiter::kJointCount>;

constexpr JointArray kVelocityLimits{0.20, 0.20, 0.20, 0.20, 0.30, 0.30, 0.30};
constexpr JointArray kAccelerationLimits{0.30, 0.30, 0.30, 0.30, 0.50, 0.50, 0.50};
constexpr JointArray kJerkLimits{75.0, 75.0, 75.0, 75.0, 150.0, 150.0, 150.0};

void expectWithinDerivativeLimits(
  const JointArray & velocity, const JointArray & previous_velocity,
  const JointArray & previous_acceleration)
{
  for (std::size_t index = 0; index < Limiter::kJointCount; ++index) {
    const double acceleration =
      (velocity[index] - previous_velocity[index]) / Limiter::kControlPeriod;
    const double jerk =
      (acceleration - previous_acceleration[index]) / Limiter::kControlPeriod;
    EXPECT_LE(std::abs(velocity[index]), kVelocityLimits[index] + 1e-12);
    EXPECT_LE(std::abs(acceleration), kAccelerationLimits[index] + 1e-9);
    EXPECT_LE(std::abs(jerk), kJerkLimits[index] + 1e-6);
  }
}

}  // namespace

TEST(JointVelocityRateLimiter, StepAndReversalRespectEveryDerivativeLimit)
{
  Limiter limiter;
  limiter.configure(kVelocityLimits, kAccelerationLimits, kJerkLimits);

  JointArray previous_velocity{};
  JointArray previous_acceleration{};
  JointArray target{};
  for (int step = 0; step < 6000; ++step) {
    const double sign = step < 2000 ? 1.0 : (step < 4000 ? -1.0 : 0.0);
    for (std::size_t index = 0; index < Limiter::kJointCount; ++index) {
      target[index] = sign * 2.0 * kVelocityLimits[index];
    }

    const JointArray velocity = limiter.update(target);
    expectWithinDerivativeLimits(velocity, previous_velocity, previous_acceleration);
    previous_velocity = velocity;
    previous_acceleration = limiter.acceleration();
  }

  EXPECT_TRUE(limiter.stationary(1e-8, 1e-8));
}

TEST(JointVelocityRateLimiter, RandomDiscontinuousTargetsRemainFciCompliant)
{
  Limiter limiter;
  limiter.configure(kVelocityLimits, kAccelerationLimits, kJerkLimits);

  std::mt19937 generator(42U);
  std::uniform_real_distribution<double> target_distribution(-2.0, 2.0);
  JointArray previous_velocity{};
  JointArray previous_acceleration{};
  JointArray target{};

  for (int step = 0; step < 100000; ++step) {
    if (step % 7 == 0) {
      for (double & value : target) {
        value = target_distribution(generator);
      }
    }
    const JointArray velocity = limiter.update(target);
    expectWithinDerivativeLimits(velocity, previous_velocity, previous_acceleration);
    previous_velocity = velocity;
    previous_acceleration = limiter.acceleration();
  }
}

TEST(JointVelocityRateLimiter, TimeoutTargetRampsToZeroInsteadOfJumping)
{
  Limiter limiter;
  limiter.configure(kVelocityLimits, kAccelerationLimits, kJerkLimits);

  JointArray target{};
  target.fill(0.1);
  for (int step = 0; step < 1000; ++step) {
    limiter.update(target);
  }

  const JointArray before_timeout = limiter.velocity();
  const JointArray previous_acceleration = limiter.acceleration();
  target.fill(0.0);
  const JointArray first_halt_command = limiter.update(target);

  expectWithinDerivativeLimits(first_halt_command, before_timeout, previous_acceleration);
  EXPECT_GT(first_halt_command[0], 0.0);

  for (int step = 0; step < 2000; ++step) {
    limiter.update(target);
  }
  EXPECT_TRUE(limiter.stationary(1e-8, 1e-8));
}

TEST(JointVelocityRateLimiter, RejectsNonFiniteAndUnsafeConfiguration)
{
  Limiter limiter;
  JointArray invalid_acceleration = kAccelerationLimits;
  invalid_acceleration[0] = Limiter::kLibfrankaMaxJointAcceleration;
  EXPECT_THROW(
    limiter.configure(kVelocityLimits, invalid_acceleration, kJerkLimits),
    std::invalid_argument);

  limiter.configure(kVelocityLimits, kAccelerationLimits, kJerkLimits);
  JointArray target{};
  target[3] = std::numeric_limits<double>::quiet_NaN();
  EXPECT_THROW(limiter.update(target), std::invalid_argument);
}
