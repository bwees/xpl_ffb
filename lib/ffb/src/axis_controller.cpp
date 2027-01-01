#include "axis_controller.hpp"

#include <algorithm>
#include <cstdlib>

#include "hot.hpp"

namespace ffb {
namespace {

constexpr int32_t kMaxTicksWithoutSample = 5;
constexpr int32_t kMaxInnovation = fromDegrees(10);
constexpr int32_t kTravelMargin = fromDegrees(1.8 * kBeltRatio);

constexpr int kScaleBits = 32;
constexpr int kVelocityFilterShift = 3;

// The sensor delay, the SPI pipeline, the calculation and the PWM latch are together about 3.5 ticks.
constexpr int32_t kCommutationLeadHalfTicks = 7;

constexpr int32_t kFullTorqueTicks = ticksFromMilliseconds(10);
constexpr Q16 kMaxTorqueStep = kOne / kFullTorqueTicks;

constexpr Angle kQuarterTurn = 1u << 30;
constexpr double kPi = 3.14159265358979;
constexpr double kTurnsPerSecondPerVelocity = kLoopHz / kTurn / (1 << AngleObserver::kVelocityFractionBits);
constexpr auto kCurrentLagScale = static_cast<int64_t>(2 * kPi * kPolePairs * kTurnsPerSecondPerVelocity *
                                                       kCoilTimeConstantSeconds * kOne * (1LL << kScaleBits));

// About one motor turn each second. Without this limit, a released stick moves too fast.
constexpr Q16 kMaxLagWithMotion = toQ16(0.9);

constexpr int32_t millivoltsScale(int32_t millivoltsPerTurnPerSecond) {
  return static_cast<int32_t>(millivoltsPerTurnPerSecond * kTurnsPerSecondPerVelocity *
                              static_cast<double>(1LL << kScaleBits));
}

// From this part of the torque limit to the full limit, the brake replaces the back-EMF compensation.
constexpr Q16 kBrakeStart = toQ16(0.8);
constexpr int32_t kBrakeSlope = 5;
constexpr int32_t kBrakeScale = millivoltsScale(1500);

constexpr int32_t kDeadTimeSaturationMillivolts = 100;
constexpr int kPositionScaleShift = 48;

}  // namespace

void AxisController::setCalibration(const AxisCalibration& calibration) {
  calibration_ = calibration;
  const int64_t fullScale =
      static_cast<int64_t>((isCalibrated() ? calibration_.halfTravel : kNominalHalfTravel) * kFullScalePerHalfTravel);
  positionScale_ = (1LL << kPositionScaleShift) / fullScale;
  velocityScale_ =
      (static_cast<int64_t>(kLoopHz) << (kPositionScaleShift - AngleObserver::kVelocityFractionBits)) / fullScale;
}

void AxisController::configure(const Settings& settings, bool inverted) {
  axisSign_ = inverted ? -1 : 1;
  torqueLimitMillivolts_ = settings.get(SettingId::TorqueLimitMillivolts);
  deadTimeMillivolts_ = static_cast<int32_t>(static_cast<int64_t>(settings.get(SettingId::DeadTimeNanoseconds)) *
                                             kSupplyMillivolts / (1000000000LL / kLoopHz));
  backEmfScale_ = millivoltsScale(settings.get(SettingId::BackEmfMillivoltsPerTurnPerSecond));
}

FFB_HOT void AxisController::observe(const EncoderSample& sample) {
  raw_ = sample.raw;
  observer_.predict();
  rotor_.predict();
  const Angle measured = angleFromEncoder(sample.raw);
  const bool usable = sample.valid && (!tracking_ || isWithin(observer_.innovation(measured), kMaxInnovation));
  if (usable) {
    ticksSinceGoodSample_ = 0;
    if (tracking_) {
      observer_.correct(measured);
      rotor_.correct(measured);
    } else {
      observer_.reset(measured);
      rotor_.reset(measured);
      slowVelocity_ = 0;
      tracking_ = true;
    }
    if (!hasPowerOnAngle_) {
      powerOnAngle_ = measured;
      hasPowerOnAngle_ = true;
    }
  } else {
    ++encoderErrors_;
    if (++ticksSinceGoodSample_ >= kMaxTicksWithoutSample) {
      tracking_ = false;
      observer_.reset(observer_.angle());
      rotor_.reset(observer_.angle());
    }
  }
  slowVelocity_ += (velocity() - slowVelocity_) >> kVelocityFilterShift;
}

FFB_HOT bool AxisController::isInsideTravel() const { return calibration_.isInsideTravel(observer_.angle(), kTravelMargin); }

int32_t AxisController::electricalDirectionTowardCentre() const {
  return difference(calibration_.centre, observer_.angle()) >= 0 ? calibration_.motorDirection
                                                                 : -calibration_.motorDirection;
}

FFB_HOT Q16 AxisController::position() const {
  const Angle centre = isCalibrated() ? calibration_.centre : powerOnAngle_;
  const int64_t scaled = difference(observer_.angle(), centre) * positionScale_;
  return axisSign_ * static_cast<Q16>(scaled >> kScaleBits);
}

FFB_HOT Q16 AxisController::velocity() const {
  return axisSign_ * static_cast<Q16>((observer_.velocity() * velocityScale_) >> kScaleBits);
}

void AxisController::resetForce() {
  effect_ = EffectModel{};
  torque_ = 0;
}

FFB_HOT CoilVoltages AxisController::driveForce(Q16 gain, const RippleCorrection& ripple) {
  const Q16 wanted = multiply(effect_.torque(position(), slowVelocity_), gain);
  torque_ = approach(torque_, wanted, kMaxTorqueStep);

  const Angle electrical = calibration_.electricalAngle(rotor_.angleAfterHalfTicks(kCommutationLeadHalfTicks));
  const int32_t torque = multiply(torque_ * axisSign_, torqueLimitMillivolts_);
  const int32_t forCurrent = torque + multiply(ripple.millivoltsAt(electrical, torque), gain);
  const bool drivesMotion = (forCurrent > 0) == (rotor_.velocity() > 0);
  const Angle forward = electrical + kQuarterTurn;
  const CoilVoltages steady = driveVector({forward, forCurrent * calibration_.motorDirection},
                                          multiply(speedMillivolts(drivesMotion), gain) * calibration_.motorDirection);

  // The coil inductance delays the current. A voltage 90 degrees ahead of the current cancels the delay.
  const auto currentLag = static_cast<Q16>((rotor_.velocity() * kCurrentLagScale) >> kScaleBits);
  const Q16 lag = drivesMotion ? clampMagnitude(currentLag, kMaxLagWithMotion) : currentLag;
  const CoilVoltages ahead = coilVoltages({forward + kQuarterTurn, multiply(forCurrent, lag)}, kSupplyMillivolts);
  return {clampMagnitude(steady.a + ahead.a, kSupplyMillivolts), clampMagnitude(steady.b + ahead.b, kSupplyMillivolts)};
}

// A motion against the full torque of the motor means that the hand is stronger. The brake keeps this motion slow.
FFB_HOT int32_t AxisController::speedMillivolts(bool drivesMotion) const {
  const auto scaled = [](int32_t velocity, int32_t scale) {
    return static_cast<int32_t>((static_cast<int64_t>(velocity) * scale) >> kScaleBits);
  };
  const Q16 brake = drivesMotion ? 0 : std::max<Q16>(std::abs(torque_) - kBrakeStart, 0) * kBrakeSlope;
  const int32_t compensation = scaled(observer_.velocity(), backEmfScale_);
  const int32_t resistance = scaled(rotor_.velocity(), kBrakeScale);
  return multiply(compensation, kOne - brake) - multiply(resistance, brake);
}

// The dead time error has the sign of the coil current. The back-EMF part of the voltage makes no current.
// The voltage limit includes the back-EMF part, because it also limits the speed of a released stick.
FFB_HOT CoilVoltages AxisController::driveVector(const VoltageVector& vector, int32_t backEmfMillivolts) const {
  const CoilVoltages forCurrent = coilVoltages(vector);
  const CoilVoltages total = coilVoltages({vector.electricalAngle, vector.millivolts + backEmfMillivolts});
  return {total.a + deadTimeError(forCurrent.a), total.b + deadTimeError(forCurrent.b)};
}

FFB_HOT CoilVoltages AxisController::coilVoltages(const VoltageVector& vector, int32_t limitMillivolts) {
  const int32_t millivolts = clampMagnitude(vector.millivolts, limitMillivolts);
  return {(millivolts * cosineQ15(vector.electricalAngle)) >> 15, (millivolts * sineQ15(vector.electricalAngle)) >> 15};
}

FFB_HOT int32_t AxisController::deadTimeError(int32_t millivolts) const {
  return deadTimeMillivolts_ * clampMagnitude(millivolts, kDeadTimeSaturationMillivolts) / kDeadTimeSaturationMillivolts;
}

}  // namespace ffb
