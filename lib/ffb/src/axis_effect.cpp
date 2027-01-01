#include "axis_effect.hpp"

#include <algorithm>

#include "hot.hpp"

namespace ffb {
namespace {

constexpr Q16 kCentreForceSlope = toQ16(50);
constexpr Q16 kFrictionSlope = toQ16(10);
constexpr Q16 kMaxFrictionDamping = toQ16(0.15);
constexpr Q16 kMaxPositionError = toQ16(2);
constexpr Q16 kMaxVelocity = toQ16(30);
constexpr Q16 kSoftStopWidth = kOne / 20;
constexpr Q16 kSoftStopStiffness = 20 * kOne;

Q16 softStopTorque(Q16 position) {
  const Q16 beyond = position - clampMagnitude(position, kOne);
  return -multiply(clampMagnitude(beyond, 2 * kSoftStopWidth), kSoftStopStiffness);
}

}  // namespace

FFB_HOT void EffectModel::blendToward(const AxisEffect& target, EffectBlend blend) {
  const int shift = static_cast<int>(blend);
  stiffness_.toward(target.stiffness, shift);
  centre_.toward(target.centre, shift);
  centreForce_.toward(target.centreForce, shift);
  damping_.toward(target.damping, shift);
  friction_.toward(target.friction, shift);
  constantTorque_.toward(target.constantTorque, shift);
  shakeAmplitude_.toward(target.shakeAmplitude, shift);
  if (target.shakeStep != 0) {
    shakeStep_ = target.shakeStep;
  }
}

FFB_HOT Q16 EffectModel::torque(Q16 position, Q16 velocity) {
  const Q16 error = clampMagnitude(centre_.value() - position, kMaxPositionError);
  const Q16 speed = clampMagnitude(velocity, kMaxVelocity);
  shakePhase_ += shakeStep_;

  int32_t total = multiply(error, stiffness_.value());
  total -= multiply(speed, damping_.value());
  total += clampMagnitude(multiply(error, multiply(centreForce_.value(), kCentreForceSlope)), centreForce_.value());
  const Q16 frictionDamping = std::min(multiply(friction_.value(), kFrictionSlope), kMaxFrictionDamping);
  total -= clampMagnitude(multiply(speed, frictionDamping), friction_.value());
  total += constantTorque_.value();
  total += multiply(sineQ15(shakePhase_) * 2, shakeAmplitude_.value());
  return clampMagnitude(clampMagnitude(total, kOne) + softStopTorque(position), kOne);
}

}  // namespace ffb
