#include <gtest/gtest.h>

#include <Eigen/Core>
#include <Eigen/Geometry>

#include <algorithm>
#include <cmath>

#include "phantom_panda_teleop/haptic_mapping.hpp"
#include "phantom_panda_teleop/rcm_geometry.hpp"
#include "phantom_panda_teleop/realtime_mapping.hpp"

TEST(RealtimeMapping, AdaptiveClampUsesOneDirectionPreservingScale)
{
  const Eigen::Vector3d velocity(0.8, -0.4, 0.2);
  const Eigen::Vector3d acceleration(8.0, -4.0, 2.0);
  const double scale = phantom_panda_teleop::adaptiveMotionScale(
    velocity, acceleration, 0.25, 3.0);

  EXPECT_GT(scale, 0.0);
  EXPECT_LT(scale, 1.0);
  EXPECT_TRUE((scale * velocity).normalized().isApprox(velocity.normalized(), 1e-15));
  EXPECT_LE((scale * velocity).norm(), 0.25 + 1e-15);
  EXPECT_LE((scale * acceleration).norm(), 3.0 + 1e-15);
}

TEST(RealtimeMapping, RapidZigzagMaintainsExactCoupledRcmInvariant)
{
  constexpr double sample_rate = 1000.0;
  constexpr double dt = 1.0 / sample_rate;
  constexpr double tool_length = 0.25;
  const Eigen::Vector3d rcm(0.57, 0.0, 0.175);
  const Eigen::Vector3d start_axis(0.0, 0.0, 1.0);
  const Eigen::Quaterniond start_orientation =
    Eigen::Quaterniond::FromTwoVectors(Eigen::Vector3d::UnitZ(), -start_axis);
  const Eigen::Vector3d start_tip = rcm - 0.08 * start_axis;
  const Eigen::Vector3d scales(0.2, 0.2, 0.2);

  phantom_panda_teleop::FirstOrderLowPassVector3 filter;
  filter.setup(18.0, sample_rate);
  Eigen::Vector3d previous_master = Eigen::Vector3d::Zero();
  Eigen::Vector3d previous_velocity = Eigen::Vector3d::Zero();
  double maximum_line_error = 0.0;

  for (int step = 0; step < 20000; ++step) {
    const double time = step * dt;
    // Alternating high-frequency diagonals plus periodic discontinuities exercise
    // velocity reversals, the cone projection, and near-apex direction handling.
    Eigen::Vector3d master(
      0.055 * std::sin(2.0 * M_PI * 9.0 * time),
      0.045 * std::asin(std::sin(2.0 * M_PI * 13.0 * time)) / M_PI_2,
      0.040 * std::sin(2.0 * M_PI * 7.0 * time));
    if (step % 997 == 0) {
      master += Eigen::Vector3d(0.12, -0.10, 0.08);
    }

    const Eigen::Vector3d velocity = (master - previous_master) / dt;
    const Eigen::Vector3d acceleration = (velocity - previous_velocity) / dt;
    const double adaptive_scale = phantom_panda_teleop::adaptiveMotionScale(
      velocity, acceleration, 0.25, 3.0);
    EXPECT_TRUE(std::isfinite(adaptive_scale));
    EXPECT_GE(adaptive_scale, 0.0);
    EXPECT_LE(adaptive_scale, 1.0);

    const Eigen::Vector3d filtered = filter.filter(
      phantom_panda_teleop::applyRadialDeadband(master, 0.0004));
    const Eigen::Vector3d mapped =
      phantom_panda_teleop::mapAndScaleHapticDisplacement(filtered, scales);
    const auto target = phantom_panda_teleop::coupledPoseTargetWithRcm(
      start_tip + mapped, rcm, start_axis, start_orientation, tool_length,
      0.002, 0.23, M_PI / 3.0, 0.02);

    const Eigen::Vector3d pose_axis =
      target.flange_orientation.toRotationMatrix().col(2).normalized();
    const double line_error = phantom_panda_teleop::pointToShaftLineDistance(
      rcm, target.geometry.flange_position, pose_axis);
    maximum_line_error = std::max(maximum_line_error, line_error);

    EXPECT_TRUE(target.geometry.tip_position.allFinite());
    EXPECT_TRUE(target.geometry.flange_position.allFinite());
    EXPECT_TRUE(target.geometry.shaft_axis.allFinite());
    EXPECT_TRUE(target.flange_orientation.coeffs().allFinite());
    EXPECT_NEAR(pose_axis.dot(-target.geometry.shaft_axis), 1.0, 1e-12);
    EXPECT_LE(line_error, 1e-12);

    previous_master = master;
    previous_velocity = velocity;
  }

  // This is far below 0.0005 mm, so a millimetre report always displays 0.000 mm.
  EXPECT_LE(maximum_line_error * 1000.0, 5e-10);
}
