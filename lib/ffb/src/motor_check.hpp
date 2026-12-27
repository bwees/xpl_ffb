#pragma once

#include <cstdint>

#include "calibration_routine.hpp"

namespace ffb {

enum class MotorCheckStatus : uint8_t { Running, Passed, NoResponse, Misaligned };

// Holds the rotor at its present electrical angle, then moves it 60 electrical degrees toward the centre.
// A correct answer proves the supply, the wiring, the driver, and the saved electrical angle.
class MotorCheck {
 public:
  MotorCheck(Angle electricalAngle, int32_t electricalDirection, int32_t millivolts)
      : start_(electricalAngle), direction_(electricalDirection), millivolts_(millivolts) {}

  VoltageVector tick(Angle electricalAngle);

  MotorCheckStatus status() const { return status_; }

 private:
  Angle start_;
  int32_t direction_;
  int32_t millivolts_;
  int32_t ticks_ = 0;
  int64_t settled_ = 0;
  MotorCheckStatus status_ = MotorCheckStatus::Running;
};

}  // namespace ffb
