#pragma once

#include "angle.hpp"
#include "fixed_point.hpp"
#include "machine.hpp"

namespace ffb {

// Second-order tracking filter. It has no steady lag at constant speed.
template <int kBandwidthHz>
class TrackingFilter {
 public:
  void reset(Angle measured) {
    angle_ = measured;
    velocity_ = 0;
  }

  void predict() { angle_ += velocity_ >> kVelocityFractionBits; }

  int32_t innovation(Angle measured) const { return difference(measured, angle_); }

  void correct(Angle measured) {
    const int32_t error = innovation(measured);
    angle_ += multiply(error, kProportional);
    const auto change = static_cast<int32_t>((static_cast<int64_t>(error) * kIntegral) >> (16 - kVelocityFractionBits));
    velocity_ = clampMagnitude(velocity_ + change, kMaxVelocity);
  }

  Angle angle() const { return angle_; }

  Angle angleAfterHalfTicks(int32_t halfTicks) const {
    return angle_ + static_cast<int32_t>((static_cast<int64_t>(velocity_) * halfTicks) >> (kVelocityFractionBits + 1));
  }

  int32_t velocity() const { return velocity_; }

  static constexpr int kVelocityFractionBits = 8;

 private:
  // A higher value is too large for 32 bits.
  static constexpr double kMaxDegreesPerSecond = 6000;
  static constexpr double kBandwidthRadiansPerTick = 2.0 * 3.14159265358979 * kBandwidthHz / kLoopHz;
  static constexpr Q16 kProportional = toQ16(2.0 * kBandwidthRadiansPerTick);
  static constexpr Q16 kIntegral = toQ16(kBandwidthRadiansPerTick * kBandwidthRadiansPerTick);

  static constexpr int32_t kMaxVelocity =
      static_cast<int32_t>(kMaxDegreesPerSecond / 360.0 * kTurn / kLoopHz * (1 << kVelocityFractionBits));

  Angle angle_ = 0;
  int32_t velocity_ = 0;
};

using AngleObserver = TrackingFilter<100>;
using RotorObserver = TrackingFilter<400>;

}  // namespace ffb
