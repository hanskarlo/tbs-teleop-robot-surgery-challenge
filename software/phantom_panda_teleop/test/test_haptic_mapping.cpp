#include <gtest/gtest.h>

#include <Eigen/Dense>

#include "phantom_panda_teleop/haptic_mapping.hpp"

TEST(HapticMapping, MapsPhysicalHapticAxesToRobotBaseAxes)
{
  const Eigen::Vector3d scales(0.1, 0.2, 0.3);

  EXPECT_TRUE(
    phantom_panda_teleop::mapAndScaleHapticDisplacement(
      Eigen::Vector3d::UnitX(), scales).isApprox(Eigen::Vector3d(0.0, -0.2, 0.0)));
  EXPECT_TRUE(
    phantom_panda_teleop::mapAndScaleHapticDisplacement(
      Eigen::Vector3d::UnitY(), scales).isApprox(Eigen::Vector3d(0.0, 0.0, 0.3)));
  EXPECT_TRUE(
    phantom_panda_teleop::mapAndScaleHapticDisplacement(
      Eigen::Vector3d::UnitZ(), scales).isApprox(Eigen::Vector3d(-0.1, 0.0, 0.0)));
}

TEST(HapticMapping, ZeroScaleDisablesOnlyItsRobotAxis)
{
  const Eigen::Vector3d scales(0.0, 0.2, 0.3);
  const Eigen::Vector3d mapped =
    phantom_panda_teleop::mapAndScaleHapticDisplacement(
    Eigen::Vector3d(1.0, 2.0, 3.0), scales);

  EXPECT_TRUE(mapped.isApprox(Eigen::Vector3d(0.0, -0.2, 0.6)));
}
