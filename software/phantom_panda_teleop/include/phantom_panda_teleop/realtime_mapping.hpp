#pragma once

#include <Eigen/Core>

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace phantom_panda_teleop
{

// A minimum-phase, first-order low-pass filter. All state is fixed-size and update()
// performs no allocation. Compared with the former two-pole filter this introduces
// only one pole of group delay while retaining useful tremor attenuation.
class FirstOrderLowPassVector3
{
public:
  void setup(double cutoff_frequency, double sample_rate)
  {
    if (!std::isfinite(cutoff_frequency) || !std::isfinite(sample_rate) ||
      cutoff_frequency <= 0.0 || sample_rate <= 0.0)
    {
      throw std::invalid_argument("Low-pass cutoff and sample rate must be positive.");
    }
    alpha_ = 1.0 - std::exp(-2.0 * M_PI * cutoff_frequency / sample_rate);
    reset();
  }

  void reset() noexcept
  {
    state_.setZero();
    initialized_ = false;
  }

  Eigen::Vector3d filter(const Eigen::Vector3d & input) noexcept
  {
    if (!initialized_) {
      state_ = input;
      initialized_ = true;
    } else {
      state_ += alpha_ * (input - state_);
    }
    return state_;
  }

  double alpha() const noexcept {return alpha_;}

private:
  Eigen::Vector3d state_{Eigen::Vector3d::Zero()};
  double alpha_{1.0};
  bool initialized_{false};
};

inline Eigen::Vector3d applyRadialDeadband(
  const Eigen::Vector3d & input, double deadband) noexcept
{
  const double magnitude = input.norm();
  if (!std::isfinite(magnitude) || magnitude <= deadband) {
    return Eigen::Vector3d::Zero();
  }
  return (1.0 - deadband / magnitude) * input;
}

// Returns one common scale for every component of the coupled RCM command. A common
// factor preserves spatial direction and the pivot relationship; per-axis clipping does not.
inline double adaptiveMotionScale(
  const Eigen::Vector3d & master_velocity,
  const Eigen::Vector3d & master_acceleration,
  double maximum_velocity,
  double maximum_acceleration,
  double minimum_scale = 0.0) noexcept
{
  if (!master_velocity.allFinite() || !master_acceleration.allFinite() ||
    !std::isfinite(maximum_velocity) || !std::isfinite(maximum_acceleration) ||
    maximum_velocity <= 0.0 || maximum_acceleration <= 0.0)
  {
    return 0.0;
  }

  double scale = 1.0;
  const double speed = master_velocity.norm();
  const double acceleration = master_acceleration.norm();
  if (speed > maximum_velocity) {
    scale = maximum_velocity / speed;
  }
  if (acceleration > maximum_acceleration) {
    scale = std::min(scale, maximum_acceleration / acceleration);
  }
  return std::clamp(scale, std::clamp(minimum_scale, 0.0, 1.0), 1.0);
}

}  // namespace phantom_panda_teleop
