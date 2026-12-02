#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <stdexcept>

namespace phantom_panda_teleop
{

// Stateful joint-velocity limiter for Franka's fixed 1 kHz FCI motion-generator
// interface. Keeping this at the final ros2_control layer is important: limiting
// only the 100 Hz ROS command stream still presents velocity steps to FCI.
class JointVelocityRateLimiter
{
public:
  static constexpr std::size_t kJointCount = 7;
  static constexpr double kControlPeriod = 1e-3;
  static constexpr double kLibfrankaMaxJointAcceleration = 10.0 - 1e-3;
  static constexpr double kLibfrankaMaxJointJerk = 5000.0 - 1e-3;

  void configure(
    const std::array<double, kJointCount> & max_velocity,
    const std::array<double, kJointCount> & max_acceleration,
    const std::array<double, kJointCount> & max_jerk)
  {
    for (std::size_t index = 0; index < kJointCount; ++index) {
      if (!std::isfinite(max_velocity[index]) || max_velocity[index] <= 0.0 ||
        !std::isfinite(max_acceleration[index]) || max_acceleration[index] <= 0.0 ||
        !std::isfinite(max_jerk[index]) || max_jerk[index] <= 0.0 ||
        max_acceleration[index] >= kLibfrankaMaxJointAcceleration ||
        max_jerk[index] >= kLibfrankaMaxJointJerk)
      {
        throw std::invalid_argument(
                "Joint limits must be finite, positive, and strictly below libfranka limits");
      }
    }

    max_velocity_ = max_velocity;
    max_acceleration_ = max_acceleration;
    max_jerk_ = max_jerk;
    configured_ = true;
    reset();
  }

  void reset(
    const std::array<double, kJointCount> & velocity = {},
    const std::array<double, kJointCount> & acceleration = {})
  {
    for (std::size_t index = 0; index < kJointCount; ++index) {
      if (!std::isfinite(velocity[index]) || !std::isfinite(acceleration[index])) {
        throw std::invalid_argument("Limiter state must be finite");
      }
      if (configured_ &&
        (std::abs(velocity[index]) > max_velocity_[index] ||
        std::abs(acceleration[index]) > max_acceleration_[index]))
      {
        throw std::invalid_argument("Limiter state exceeds configured limits");
      }
    }
    velocity_ = velocity;
    acceleration_ = acceleration;
  }

  const std::array<double, kJointCount> & update(
    const std::array<double, kJointCount> & target_velocity)
  {
    if (!configured_) {
      throw std::logic_error("Joint velocity limiter has not been configured");
    }

    const auto previous_velocity = velocity_;
    for (std::size_t index = 0; index < kJointCount; ++index) {
      if (!std::isfinite(target_velocity[index])) {
        throw std::invalid_argument("Target joint velocity must be finite");
      }

      const double bounded_target = std::clamp(
        target_velocity[index], -max_velocity_[index], max_velocity_[index]);
      velocity_[index] = limitVelocity(
        max_velocity_[index], -max_velocity_[index], max_acceleration_[index],
        max_jerk_[index], bounded_target, previous_velocity[index], acceleration_[index]);
      acceleration_[index] =
        (velocity_[index] - previous_velocity[index]) / kControlPeriod;
    }
    return velocity_;
  }

  [[nodiscard]] bool stationary(double velocity_tolerance, double acceleration_tolerance) const
  {
    if (!std::isfinite(velocity_tolerance) || velocity_tolerance < 0.0 ||
      !std::isfinite(acceleration_tolerance) || acceleration_tolerance < 0.0)
    {
      return false;
    }
    for (std::size_t index = 0; index < kJointCount; ++index) {
      if (std::abs(velocity_[index]) > velocity_tolerance ||
        std::abs(acceleration_[index]) > acceleration_tolerance)
      {
        return false;
      }
    }
    return true;
  }

  [[nodiscard]] const std::array<double, kJointCount> & velocity() const
  {
    return velocity_;
  }

  [[nodiscard]] const std::array<double, kJointCount> & acceleration() const
  {
    return acceleration_;
  }

private:
  // Equivalent to libfranka's joint-velocity limitRate overload. It is kept
  // local so this ROS package does not acquire a link-time libfranka dependency.
  static double limitVelocity(
    double upper_velocity, double lower_velocity, double max_acceleration, double max_jerk,
    double target_velocity, double previous_velocity, double previous_acceleration)
  {
    const double requested_jerk =
      (((target_velocity - previous_velocity) / kControlPeriod) - previous_acceleration) /
      kControlPeriod;
    const double acceleration = previous_acceleration +
      std::clamp(requested_jerk, -max_jerk, max_jerk) * kControlPeriod;

    const double safe_max_acceleration = std::min(
      (max_jerk / max_acceleration) * (upper_velocity - previous_velocity), max_acceleration);
    const double safe_min_acceleration = std::max(
      (max_jerk / max_acceleration) * (lower_velocity - previous_velocity), -max_acceleration);
    return previous_velocity +
           std::clamp(acceleration, safe_min_acceleration, safe_max_acceleration) *
           kControlPeriod;
  }

  std::array<double, kJointCount> max_velocity_{};
  std::array<double, kJointCount> max_acceleration_{};
  std::array<double, kJointCount> max_jerk_{};
  std::array<double, kJointCount> velocity_{};
  std::array<double, kJointCount> acceleration_{};
  bool configured_{false};
};

}  // namespace phantom_panda_teleop
