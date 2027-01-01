#pragma once

#include <array>
#include <cstdint>

#include "angle.hpp"
#include "axis_calibration.hpp"

namespace ffb {

struct VoltageVector {
  Angle electricalAngle = 0;
  int32_t millivolts = 0;
};

enum class CalibrationStatus : uint8_t { Running, Done, NoMotion, NoEndStop, InconsistentMotion };

// Turns a voltage vector slowly from a held position, so that the rotor follows it as a stepper motor.
// It finds both end stops and records the electrical angle at each encoder angle in both directions.
// The mean of the two directions removes the error from friction.
// It does not remove the error from a constant load, such as a hand on the stick.
class CalibrationRoutine {
 public:
  CalibrationRoutine(Angle encoder, const VoltageVector& held)
      : millivolts_(held.millivolts), lastEncoder_(encoder), vector_(held.electricalAngle) {}

  VoltageVector tick(Angle encoder);

  CalibrationStatus status() const { return status_; }
  const AxisCalibration& result() const { return result_; }

 private:
  enum class Phase : uint8_t { SeekStop, SweepOut, SweepBack, Evaluate, ReturnToCentre };
  enum class Motion : uint8_t { Moving, Blocked };

  struct Pass {
    std::array<int64_t, AxisCalibration::kBins> sum{};
    std::array<int32_t, AxisCalibration::kBins> samples{};
  };

  void enter(Phase phase);
  void reverse();
  void advanceVector();
  void onWindowEnd();
  void onSeekBlocked();
  Motion assessWindow();
  int64_t furthestTravel() const { return motorDirection_ * sweepDirection_ > 0 ? highest_ : lowest_; }
  void record(Pass& pass, Angle encoder);
  bool measureTravel();
  void evaluate();
  bool isMeasured(int bin) const;
  void averageBin(int bin);
  bool completeTable();
  void fail(CalibrationStatus reason) { status_ = reason; }

  int32_t millivolts_;
  Angle lastEncoder_;
  Angle vector_;
  int64_t travelled_ = 0;
  int64_t lowest_ = 0;
  int64_t highest_ = 0;
  Phase phase_ = Phase::SeekStop;
  CalibrationStatus status_ = CalibrationStatus::Running;

  int32_t sweepDirection_ = 1;
  int32_t motorDirection_ = 0;
  bool searchedOtherWay_ = false;
  uint32_t windowProgress_ = 0;
  int64_t windowStart_ = 0;
  int32_t settlingWindows_ = 0;

  int64_t firstStop_ = 0;
  int64_t secondStop_ = 0;
  std::array<Angle, AxisCalibration::kBins> references_{};
  int evaluatedBins_ = 0;
  Pass out_;
  Pass back_;
  AxisCalibration result_;
};

}  // namespace ffb
