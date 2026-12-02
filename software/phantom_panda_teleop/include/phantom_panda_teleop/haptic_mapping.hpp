#pragma once

#include <Eigen/Dense>

namespace phantom_panda_teleop
{

inline const Eigen::Matrix3d & hapticToRobotRotation()
{
  static const Eigen::Matrix3d rotation = []() {
      Eigen::Matrix3d value;
      value <<
        0.0, 0.0, -1.0,
        -1.0, 0.0, 0.0,
        0.0, 1.0, 0.0;
      return value;
    }();
  return rotation;
}

inline Eigen::Vector3d mapAndScaleHapticDisplacement(
  const Eigen::Vector3d & haptic_displacement,
  const Eigen::Vector3d & robot_axis_position_scales)
{
  const Eigen::Vector3d robot_displacement =
    hapticToRobotRotation() * haptic_displacement;
  return robot_axis_position_scales.cwiseProduct(robot_displacement);
}

}  // namespace phantom_panda_teleop
