#pragma once

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <stdexcept>

namespace phantom_panda_teleop
{

enum class RcmRecoveryTransition
{
  NONE,
  ENTERED,
  COMPLETED
};

// A Schmitt-trigger style recovery latch. Recovery starts immediately at the
// outer threshold, but it only completes after the error remains inside the
// smaller exit threshold for several consecutive control samples. This keeps
// measurement noise at one threshold from toggling recovery every cycle.
class RcmRecoveryHysteresis
{
public:
  void setup(double enter_error, double exit_error, std::size_t settle_samples)
  {
    if (!std::isfinite(enter_error) || !std::isfinite(exit_error) ||
      enter_error <= 0.0 || exit_error < 0.0 || exit_error >= enter_error ||
      settle_samples == 0U)
    {
      throw std::invalid_argument("RCM recovery hysteresis parameters are invalid.");
    }
    enter_error_ = enter_error;
    exit_error_ = exit_error;
    settle_samples_ = settle_samples;
    reset(false);
  }

  void reset(bool active)
  {
    active_ = active;
    inside_exit_samples_ = 0U;
  }

  RcmRecoveryTransition update(double error)
  {
    if (!std::isfinite(error)) {
      inside_exit_samples_ = 0U;
      return RcmRecoveryTransition::NONE;
    }

    if (!active_) {
      inside_exit_samples_ = 0U;
      if (error > enter_error_) {
        active_ = true;
        return RcmRecoveryTransition::ENTERED;
      }
      return RcmRecoveryTransition::NONE;
    }

    if (error <= exit_error_) {
      ++inside_exit_samples_;
      if (inside_exit_samples_ >= settle_samples_) {
        active_ = false;
        inside_exit_samples_ = 0U;
        return RcmRecoveryTransition::COMPLETED;
      }
    } else {
      inside_exit_samples_ = 0U;
    }
    return RcmRecoveryTransition::NONE;
  }

  bool active() const {return active_;}
  std::size_t insideExitSamples() const {return inside_exit_samples_;}

private:
  double enter_error_{0.0015};
  double exit_error_{0.00075};
  std::size_t settle_samples_{1U};
  std::size_t inside_exit_samples_{0U};
  bool active_{false};
};

}  // namespace phantom_panda_teleop
