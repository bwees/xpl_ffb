#pragma once

#include <cstdint>

#include "angle_observer.hpp"
#include "axis_calibration.hpp"
#include "axis_effect.hpp"
#include "calibration_routine.hpp"
#include "ripple_correction.hpp"
#include "settings.hpp"

namespace ffb {

struct EncoderSample {
  uint16_t raw = 0;
  bool valid = false;
};

struct CoilVoltages {
  int32_t a = 0;
  int32_t b = 0;
};

class AxisController {
 public:
  void setCalibration(const AxisCalibration& calibration);
  const AxisCalibration& calibration() const { return calibration_; }
  bool isCalibrated() const { return calibration_.isValid(); }

  void configure(const Settings& settings, bool inverted);

  void observe(const EncoderSample& sample);
  bool isTracking() const { return tracking_; }
  bool isInsideTravel() const;

  Angle encoderAngle() const { return observer_.angle(); }
  Angle electricalAngle() const { return calibration_.electricalAngle(observer_.angle()); }
  int32_t electricalDirectionTowardCentre() const;

  uint16_t rawEncoder() const { return raw_; }
  uint32_t encoderErrors() const { return encoderErrors_; }
  Q16 position() const;
  Q16 velocity() const;
  Q16 torque() const { return torque_; }

  void blendToward(const AxisEffect& target, EffectBlend blend) { effect_.blendToward(target, blend); }
  void resetForce();
  CoilVoltages driveForce(Q16 gain, const RippleCorrection& ripple);
  CoilVoltages driveVector(const VoltageVector& vector, int32_t backEmfMillivolts = 0) const;

 private:
  static CoilVoltages coilVoltages(const VoltageVector& vector, int32_t limitMillivolts = kAbsoluteMaxMillivolts);
  int32_t speedMillivolts(bool drivesMotion) const;
  int32_t deadTimeError(int32_t millivolts) const;

  AxisCalibration calibration_;
  AngleObserver observer_;
  RotorObserver rotor_;
  EffectModel effect_;

  bool tracking_ = false;
  bool hasPowerOnAngle_ = false;
  Angle powerOnAngle_ = 0;
  int32_t ticksSinceGoodSample_ = 0;
  uint32_t encoderErrors_ = 0;
  uint16_t raw_ = 0;

  int64_t positionScale_ = 0;
  int64_t velocityScale_ = 0;
  Q16 slowVelocity_ = 0;
  Q16 torque_ = 0;

  int32_t axisSign_ = 1;
  int32_t torqueLimitMillivolts_ = 0;
  int32_t backEmfScale_ = 0;
  int32_t deadTimeMillivolts_ = 0;
};

}  // namespace ffb
