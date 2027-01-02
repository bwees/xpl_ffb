#include "force_feedback.hpp"

#include <algorithm>

#include "hot.hpp"

namespace ffb {
namespace {

constexpr int32_t kStartDelay = ticksFromMilliseconds(200);
constexpr int32_t kTorqueRamp = ticksFromMilliseconds(2000);
constexpr int32_t kMotorCheckRetry = ticksFromMilliseconds(2000);
constexpr int32_t kEffectTimeout = ticksFromMilliseconds(500);
constexpr int32_t kHostTimeout = ticksFromMilliseconds(3000);
constexpr int32_t kCalibrationHostTimeout = ticksFromMilliseconds(1000);
constexpr int32_t kCalibrationRamp = ticksFromMilliseconds(500);
constexpr int32_t kCalibrationAlign = ticksFromMilliseconds(250);
constexpr Angle kQuarterTurn = 1u << 30;
constexpr int32_t kLongAgo = ticksFromMilliseconds(60000);

Fault faultFrom(CalibrationStatus status) {
  switch (status) {
    case CalibrationStatus::NoMotion:
      return Fault::CalibrationNoMotion;
    case CalibrationStatus::NoEndStop:
      return Fault::CalibrationNoEndStop;
    default:
      return Fault::CalibrationInconsistent;
  }
}

}  // namespace

ForceFeedback::ForceFeedback(const MotorPresence& motors, const Settings& settings, const CalibrationSet& calibrations,
                             const RippleCorrections& rippleCorrections)
    : motors_(motors),
      settings_(settings),
      rippleCorrections_(rippleCorrections),
      ticksSinceHost_(kLongAgo),
      ticksSinceEffects_(kLongAgo) {
  for (size_t i = 0; i < kAxisCount; ++i) {
    axes_[i].setCalibration(calibrations[i]);
  }
  configureAxes();
}

void ForceFeedback::configureAxes() {
  for (size_t i = 0; i < kAxisCount; ++i) {
    axes_[i].configure(settings_, settings_.isInverted(i));
  }
}

void ForceFeedback::handle(const ControlMessage& message) {
  ticksSinceHost_ = 0;
  std::visit([this](const auto& content) { apply(content); }, message);
}

void ForceFeedback::apply(const EffectSet& effects) {
  hostEffects_ = effects;
  ticksSinceEffects_ = 0;
}

void ForceFeedback::apply(const MotorsOn&) {
  if (!isEnergised(state_)) {
    stop(State::MotorsOff, Fault::None);
    startPending_ = true;
  }
}

void ForceFeedback::apply(const MotorsOff&) { stop(State::MotorsOff, Fault::None); }

void ForceFeedback::apply(const StartCalibration&) {
  calibrationSteps_ = 0;
  for (size_t i = 0; i < kAxisCount; ++i) {
    if (motors_[i]) {
      calibrationOrder_[calibrationSteps_++] = i;
    }
  }
  if (calibrationSteps_ == 0) {
    return;
  }
  if (calibrationSteps_ > 1) {
    calibrationOrder_[calibrationSteps_++] = calibrationOrder_[0];
  }
  calibrationStep_ = 0;
  measured_ = calibrations();
  stop(State::Calibrating, Fault::None);
}

void ForceFeedback::apply(const ChangeSetting& change) {
  settings_.set(change.id, change.value);
  configureAxes();
}

void ForceFeedback::stop(State state, Fault fault) {
  state_ = state;
  fault_ = fault;
  ticksInState_ = 0;
  startPending_ = false;
  calibration_.reset();
  for (size_t i = 0; i < kAxisCount; ++i) {
    motorChecks_[i].reset();
    axes_[i].resetForce();
  }
}

void ForceFeedback::beginMotorCheck() {
  bool ready = false;
  for (size_t i = 0; i < kAxisCount; ++i) {
    if (!motors_[i]) {
      continue;
    }
    if (!axes_[i].isCalibrated()) {
      stop(State::NotCalibrated, Fault::None);
      return;
    }
    if (!axes_[i].isInsideTravel()) {
      stop(State::NotCalibrated, Fault::OutsideTravel);
      return;
    }
    ready = true;
  }
  const Fault previous = fault_;
  stop(ready ? State::MotorCheck : State::MotorsOff, previous);
  for (size_t i = 0; ready && i < kAxisCount; ++i) {
    if (motors_[i]) {
      motorChecks_[i].emplace(axes_[i].electricalAngle(), axes_[i].electricalDirectionTowardCentre(),
                              settings_.get(SettingId::CalibrationMillivolts));
    }
  }
}

// The second vector is necessary, because a rotor exactly opposite the first vector does not move.
FFB_HOT void ForceFeedback::holdForCalibration() {
  const int32_t millivolts = settings_.get(SettingId::CalibrationMillivolts);
  const bool ramping = ticksInState_ < kCalibrationRamp;
  held_.fill({ramping ? 0 : kQuarterTurn, ramping ? millivolts * ticksInState_ / kCalibrationRamp : millivolts});
  if (ticksInState_ >= kCalibrationRamp + kCalibrationAlign) {
    beginCalibrationStep();
  }
}

void ForceFeedback::beginCalibrationStep() {
  const size_t axis = calibrationOrder_[calibrationStep_];
  calibration_.emplace(axes_[axis].encoderAngle(), held_[axis]);
}

FFB_HOT Fault ForceFeedback::findFault(const TickInput& input) const {
  for (size_t i = 0; i < kAxisCount; ++i) {
    if (motors_[i] && !axes_[i].isTracking()) {
      return Fault::EncoderLost;
    }
  }
  if (!isEnergised(state_)) {
    return Fault::None;
  }
  if (input.late) {
    return Fault::LoopLate;
  }
  for (size_t i = 0; i < kAxisCount; ++i) {
    if (!motors_[i]) {
      continue;
    }
    if (state_ != State::Calibrating && !axes_[i].isInsideTravel()) {
      return Fault::OutsideTravel;
    }
  }
  return Fault::None;
}

FFB_HOT TickOutput ForceFeedback::tick(const TickInput& input) {
  for (size_t i = 0; i < kAxisCount; ++i) {
    axes_[i].observe(input.encoders[i]);
  }
  ticksSinceHost_ = std::min(ticksSinceHost_ + 1, kLongAgo);
  ticksSinceEffects_ = std::min(ticksSinceEffects_ + 1, kLongAgo);
  ticksInState_ = std::min(ticksInState_ + 1, kLongAgo);

  const bool hostConnected = hostIsRecent(kHostTimeout);
  if (!hostConnected && isEnergised(state_) && state_ != State::Calibrating) {
    stop(State::MotorsOff, Fault::None);
    startPending_ = true;
  }
  if (startPending_ && (!hostConnected || ticksInState_ < kStartDelay)) {
    return {};
  }
  if (const Fault fault = findFault(input); fault != Fault::None && state_ != State::Fault) {
    stop(fault == Fault::OutsideTravel ? State::NotCalibrated : State::Fault, fault);
    return {};
  }
  if (startPending_) {
    beginMotorCheck();
  }

  switch (state_) {
    case State::MotorCheck:
      return tickMotorCheck();
    case State::Active:
      return tickActive();
    case State::Calibrating:
      return tickCalibration();
    default:
      return {};
  }
}

FFB_HOT TickOutput ForceFeedback::tickMotorCheck() {
  TickOutput output;
  bool allPassed = true;
  for (size_t i = 0; i < kAxisCount; ++i) {
    if (!motorChecks_[i]) {
      continue;
    }
    output.coils[i] = axes_[i].driveVector(motorChecks_[i]->tick(axes_[i].electricalAngle()));
    const MotorCheckStatus status = motorChecks_[i]->status();
    output.driversEnabled |= status == MotorCheckStatus::Running;
    allPassed &= status == MotorCheckStatus::Passed;
    if (status == MotorCheckStatus::NoResponse) {
      fault_ = Fault::MotorNoResponse;
    } else if (status == MotorCheckStatus::Misaligned) {
      fault_ = Fault::MotorMisaligned;
    }
  }
  if (allPassed) {
    stop(State::Active, Fault::None);
  } else if (!output.driversEnabled && ticksInState_ >= kMotorCheckRetry) {
    beginMotorCheck();
  }
  return output;
}

FFB_HOT TickOutput ForceFeedback::tickActive() {
  const bool hostActive = ticksSinceEffects_ < kEffectTimeout;
  const AxisEffect fallback = settings_.defaultEffect();
  const Q16 gain = ticksInState_ >= kTorqueRamp ? kOne : kOne * ticksInState_ / kTorqueRamp;

  TickOutput output;
  output.driversEnabled = true;
  for (size_t i = 0; i < kAxisCount; ++i) {
    if (motors_[i]) {
      axes_[i].blendToward(hostActive ? hostEffects_[i] : fallback, hostActive ? EffectBlend::Quick : EffectBlend::Slow);
      output.coils[i] = axes_[i].driveForce(gain, rippleCorrections_[i]);
    }
  }
  return output;
}

FFB_HOT TickOutput ForceFeedback::tickCalibration() {
  if (!hostIsRecent(kCalibrationHostTimeout)) {
    stop(State::Fault, Fault::CalibrationHostLost);
    return {};
  }

  if (!calibration_) {
    holdForCalibration();
  } else {
    const size_t axis = calibrationOrder_[calibrationStep_];
    held_[axis] = calibration_->tick(axes_[axis].encoderAngle());
    const CalibrationStatus status = calibration_->status();
    if (status == CalibrationStatus::Done) {
      measured_[axis] = calibration_->result();
      if (++calibrationStep_ == calibrationSteps_) {
        for (size_t i = 0; i < kAxisCount; ++i) {
          axes_[i].setCalibration(measured_[i]);
        }
        stop(State::CalibrationDone, Fault::None);
        return {};
      }
      beginCalibrationStep();
    } else if (status != CalibrationStatus::Running) {
      stop(State::Fault, faultFrom(status));
      return {};
    }
  }

  TickOutput output;
  output.driversEnabled = true;
  for (size_t i = 0; i < kAxisCount; ++i) {
    if (motors_[i]) {
      output.coils[i] = axes_[i].driveVector(held_[i]);
    }
  }
  return output;
}

FFB_HOT Telemetry ForceFeedback::telemetry() const {
  Telemetry telemetry;
  telemetry.state = state_;
  telemetry.fault = fault_;
  telemetry.hostActive = ticksSinceEffects_ < kEffectTimeout;
  for (size_t i = 0; i < kAxisCount; ++i) {
    telemetry.axes[i] = {axes_[i].position(), axes_[i].velocity(), axes_[i].torque(), axes_[i].rawEncoder(),
                         axes_[i].encoderErrors(), axes_[i].electricalAngle()};
  }
  return telemetry;
}

CalibrationSet ForceFeedback::calibrations() const {
  CalibrationSet set;
  for (size_t i = 0; i < kAxisCount; ++i) {
    set[i] = axes_[i].calibration();
  }
  return set;
}

}  // namespace ffb
