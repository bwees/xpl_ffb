#pragma once

#include "force_feedback.hpp"

// Four PWM outputs for each motor. The two sides of a coil switch around 50 %, so that no pulse is too short
// for the BTS7960B. The PWM period is also the time base of the control loop.
class MotorOutputs {
 public:
  static void disableDrivers();
  static ffb::MotorPresence presence();

  void begin();
  void waitForPeriod();
  void write(const ffb::TickOutput& output);

 private:
  int32_t period_ = 0;
};
