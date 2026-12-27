#include "axis_controller.hpp"

#include "hot.hpp"

namespace ffb {
namespace {

constexpr int32_t kMaxTicksWithoutSample = 5;
constexpr int32_t kMaxInnovation = fromDegrees(10);
constexpr int32_t kTravelMargin = fromDegrees(5);

constexpr int kScaleBits = 32;
constexpr int kVelocityFilterShift = 5;

// The sensor delay, the SPI pipeline, the calculation and the PWM latch are together about 3.5 ticks.
constexpr int32_t kCommutationLeadHalfTicks = 7;

constexpr int32_t kFullTorqueTicks = ticksFromMilliseconds(10);
constexpr Q16 kMaxTorqueStep = kOne / kFullTorqueTicks;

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
  const double turnsPerSecondPerUnit = kLoopHz / kTurn / (1 << AngleObserver::kVelocityFractionBits);
  backEmfScale_ = static_cast<int32_t>(settings.get(SettingId::BackEmfMillivoltsPerTurnPerSecond) * turnsPerSecondPerUnit *
                                   static_cast<double>(1LL << kScaleBits));
}

FFB_HOT void AxisController::observe(const EncoderSample& sample) {
  raw_ = sample.raw;
  observer_.predict();
  const Angle measured = angleFromEncoder(sample.raw);
  const bool usable = sample.valid && (!tracking_ || isWithin(observer_.innovation(measured), kMaxInnovation));
  if (usable) {
    ticksSinceGoodSample_ = 0;
    if (tracking_) {
      observer_.correct(measured);
    } else {
      observer_.reset(measured);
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

  const Angle electrical = calibration_.electricalAngle(observer_.angleAfterHalfTicks(kCommutationLeadHalfTicks));
  const int32_t torque = multiply(torque_ * axisSign_, torqueLimitMillivolts_);
  const int32_t backEmf = static_cast<int32_t>((static_cast<int64_t>(observer_.velocity()) * backEmfScale_) >> kScaleBits);
  const int32_t forCurrent = torque + multiply(ripple.millivoltsAt(electrical, torque), gain);
  return driveVector({electrical + (1u << 30), forCurrent * calibration_.motorDirection},
                     multiply(backEmf, gain) * calibration_.motorDirection);
}

// The dead time error has the sign of the coil current. The back-EMF part of the voltage makes no current.
FFB_HOT CoilVoltages AxisController::driveVector(const VoltageVector& vector, int32_t backEmfMillivolts) const {
  const CoilVoltages forCurrent = coilVoltages(vector);
  const CoilVoltages total = coilVoltages({vector.electricalAngle, vector.millivolts + backEmfMillivolts});
  return {total.a + deadTimeError(forCurrent.a), total.b + deadTimeError(forCurrent.b)};
}

FFB_HOT CoilVoltages AxisController::coilVoltages(const VoltageVector& vector) {
  const int32_t millivolts = clampMagnitude(vector.millivolts, kAbsoluteMaxMillivolts);
  return {(millivolts * cosineQ15(vector.electricalAngle)) >> 15, (millivolts * sineQ15(vector.electricalAngle)) >> 15};
}

FFB_HOT int32_t AxisController::deadTimeError(int32_t millivolts) const {
  return deadTimeMillivolts_ * clampMagnitude(millivolts, kDeadTimeSaturationMillivolts) / kDeadTimeSaturationMillivolts;
}

}  // namespace ffb
