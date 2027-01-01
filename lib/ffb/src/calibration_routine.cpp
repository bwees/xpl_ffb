#include "calibration_routine.hpp"

#include <algorithm>
#include <cstdlib>

#include "hot.hpp"

namespace ffb {
namespace {

constexpr double kElectricalTurnsPerSecond = 3.0;
constexpr uint32_t kVectorStep = static_cast<uint32_t>(kElectricalTurnsPerSecond * kTurn / kLoopHz);
constexpr uint32_t kWindow = 1u << 30;
constexpr int32_t kExpectedWindowMotion = kWindow / kPolePairs;
constexpr int32_t kSettlingWindowsAfterReversal = 3;
constexpr int64_t kMaxTravel = 2LL * AxisCalibration::kMaxHalfTravel;
constexpr int32_t kStopRepeatability = fromDegrees(2.5);
constexpr int32_t kStopMargin = fromDegrees(4) + AxisCalibration::kBinWidth / 2;
constexpr int32_t kMaxOffsetStep = (1 << 16) / 8;

Angle binCentre(int bin) { return (static_cast<uint32_t>(bin) << (32 - AxisCalibration::kBinBits)) + AxisCalibration::kBinWidth / 2; }

}  // namespace

FFB_HOT VoltageVector CalibrationRoutine::tick(Angle encoder) {
  travelled_ += difference(encoder, lastEncoder_);
  lastEncoder_ = encoder;
  lowest_ = std::min(lowest_, travelled_);
  highest_ = std::max(highest_, travelled_);

  if (phase_ == Phase::Evaluate) {
    evaluate();
    return {vector_, millivolts_};
  }
  if (phase_ == Phase::SweepOut) {
    record(out_, encoder);
  } else if (phase_ == Phase::SweepBack) {
    record(back_, encoder);
  } else if (phase_ == Phase::ReturnToCentre &&
             std::llabs(travelled_ - firstStop_) >= std::llabs(secondStop_ - firstStop_) / 2) {
    status_ = CalibrationStatus::Done;
    return {vector_, millivolts_};
  }

  advanceVector();
  return {vector_, millivolts_};
}

void CalibrationRoutine::enter(Phase phase) {
  phase_ = phase;
  windowProgress_ = 0;
  windowStart_ = travelled_;
  lowest_ = travelled_;
  highest_ = travelled_;
}

void CalibrationRoutine::reverse() {
  sweepDirection_ = -sweepDirection_;
  settlingWindows_ = kSettlingWindowsAfterReversal;
}

FFB_HOT void CalibrationRoutine::advanceVector() {
  vector_ += static_cast<uint32_t>(sweepDirection_) * kVectorStep;
  windowProgress_ += kVectorStep;
  if (windowProgress_ >= kWindow) {
    onWindowEnd();
  }
}

CalibrationRoutine::Motion CalibrationRoutine::assessWindow() {
  const int64_t motion = (travelled_ - windowStart_) * sweepDirection_;
  windowProgress_ -= kWindow;
  windowStart_ = travelled_;
  if (settlingWindows_ > 0) {
    --settlingWindows_;
    return Motion::Moving;
  }
  if (std::llabs(motion) < kExpectedWindowMotion / 2) {
    return Motion::Blocked;
  }
  const int32_t direction = motion > 0 ? 1 : -1;
  if (motorDirection_ == 0) {
    motorDirection_ = direction;
  }
  // An end stop bends before it holds the rotor. Then the rotor slips back by one electrical turn.
  return direction == motorDirection_ ? Motion::Moving : Motion::Blocked;
}

void CalibrationRoutine::onWindowEnd() {
  const Motion motion = assessWindow();
  if (motion == Motion::Moving) {
    const int64_t legStart = phase_ == Phase::SeekStop ? 0 : phase_ == Phase::SweepBack ? secondStop_ : firstStop_;
    if (std::llabs(travelled_ - legStart) > kMaxTravel) {
      fail(CalibrationStatus::NoEndStop);
    }
    return;
  }

  switch (phase_) {
    case Phase::SeekStop:
      onSeekBlocked();
      break;
    case Phase::SweepOut:
      secondStop_ = furthestTravel();
      reverse();
      enter(Phase::SweepBack);
      break;
    case Phase::SweepBack:
      if (std::llabs(furthestTravel() - firstStop_) > kStopRepeatability || !measureTravel()) {
        fail(CalibrationStatus::InconsistentMotion);
        break;
      }
      enter(Phase::Evaluate);
      break;
    default:
      fail(CalibrationStatus::InconsistentMotion);
      break;
  }
}

void CalibrationRoutine::onSeekBlocked() {
  if (motorDirection_ != 0) {
    firstStop_ = furthestTravel();
    reverse();
    enter(Phase::SweepOut);
  } else if (!searchedOtherWay_) {
    searchedOtherWay_ = true;
    reverse();
  } else {
    fail(CalibrationStatus::NoMotion);
  }
}

FFB_HOT void CalibrationRoutine::record(Pass& pass, Angle encoder) {
  if (settlingWindows_ > 0) {
    return;
  }
  const Angle offset = vector_ - idealElectricalAngle(encoder, motorDirection_);
  const uint32_t bin = encoder >> (32 - AxisCalibration::kBinBits);
  if (out_.samples[bin] == 0 && back_.samples[bin] == 0) {
    references_[bin] = offset;
  }
  pass.sum[bin] += difference(offset, references_[bin]);
  ++pass.samples[bin];
}

bool CalibrationRoutine::measureTravel() {
  const int64_t middle = (firstStop_ + secondStop_) / 2;
  result_.centre = lastEncoder_ + static_cast<int32_t>(middle - travelled_);
  result_.halfTravel = static_cast<int32_t>(std::llabs(secondStop_ - firstStop_) / 2);
  result_.motorDirection = motorDirection_;
  return result_.isValid();
}

void CalibrationRoutine::evaluate() {
  if (evaluatedBins_ < AxisCalibration::kBins) {
    averageBin(evaluatedBins_++);
  } else if (completeTable()) {
    reverse();
    enter(Phase::ReturnToCentre);
  } else {
    fail(CalibrationStatus::InconsistentMotion);
  }
}

bool CalibrationRoutine::isMeasured(int bin) const {
  return out_.samples[bin] > 0 && back_.samples[bin] > 0 && result_.isInsideTravel(binCentre(bin), -kStopMargin);
}

void CalibrationRoutine::averageBin(int bin) {
  if (isMeasured(bin)) {
    const int64_t mean = (out_.sum[bin] / out_.samples[bin] + back_.sum[bin] / back_.samples[bin]) / 2;
    result_.electricalOffset[bin] = static_cast<uint16_t>((references_[bin] + static_cast<uint32_t>(mean)) >> 16);
  }
}

// The measured bins are one range around the centre. The bins outside get the value at the edge of that range.
bool CalibrationRoutine::completeTable() {
  const int centreBin = result_.centre >> (32 - AxisCalibration::kBinBits);
  if (!isMeasured(centreBin)) {
    return false;
  }
  for (const int side : {-1, 1}) {
    for (int distance = 1; distance <= AxisCalibration::kBins / 2; ++distance) {
      const int bin = (centreBin + side * distance) & (AxisCalibration::kBins - 1);
      const uint16_t inner = result_.electricalOffset[(bin - side) & (AxisCalibration::kBins - 1)];
      uint16_t& offset = result_.electricalOffset[bin];
      if (!isMeasured(bin)) {
        offset = inner;
      } else if (std::abs(static_cast<int16_t>(offset - inner)) > kMaxOffsetStep) {
        return false;
      }
    }
  }
  return true;
}

}  // namespace ffb
